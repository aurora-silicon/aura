/* SPDX-License-Identifier: MIT */
/*
 * T8142's commit to a sleep of the SoC.  See hv_s2r_t8142_commit.h for the order and for what can
 * go wrong here.
 *
 * Lists, order and register use are those of the Linux sleep driver (drivers/soc/apple/sleep.c,
 * GPL-2.0-only OR MIT), which takes a J815 through a deep sleep and back.
 */

#include "hv_s2r_t8142_commit.h"
#include "hv_s2r_t8142_ps.h"

#define WAKE_BASE    0x388004000ULL
#define SPMI_BASE    0x388714000ULL
#define SPMI_A0_BASE 0x388908000ULL
#define WDT_BASE     0x3882b0000ULL
#define AON_MISC     0x3882b8000ULL
#define S2R_TIMER    0x3882d4000ULL

#define PMGR "/arm-io/pmgr"

/* clang-format off */
const struct hv_s2r_t8142_window hv_s2r_t8142_commit_windows[] = {
    {PMGR, 32, 0x380700000ULL, 0x0, 0x18000},              /* power-state words */
    {PMGR, 1, 0x388280000ULL, 0x0, 0x10000},               /* the always-on ones */
    {PMGR, 4, 0x388004000ULL, 0x0, 0x50},                  /* wake sources */
    {PMGR, 38, 0x3882b8000ULL, 0x0, 0x30},                 /* the watchdog's side of the sleep */
    {PMGR, 40, 0x3882d0000ULL, 0x4000, 0x4},               /* the commit */
    {"/arm-io/wdt", 0, 0x3882b0000ULL, 0x0, 0x30},         /* watchdogs */
    {"/arm-io/nub-spmi0", 0, 0x388714000ULL, 0x0, 0x640},  /* the PMU's bus */
    {"/arm-io/nub-spmi-a0", 0, 0x388908000ULL, 0x420, 0x4},
    {PMGR, 34, 0x380724000ULL, 0x11cc, 0x28},              /* the display's power gate */
};
const size_t hv_s2r_t8142_commit_window_count = COUNT_OF(hv_s2r_t8142_commit_windows);

/*
 * Domains that do nothing in the sleep, children first.  The Linux driver's list without what it
 * keeps on by default: the battery power manager, the SoC's reset control, and the I2C and SPI
 * buses 0x348, 0x358, 0x368, 0x430, 0x438, 0x448 and 0x458.
 */
static const uint32_t off_words[HV_S2R_T8142_OFF] = {
    0xc010, 0xc008, 0xc000, 0x8020, 0x8018, 0x8010, 0x8008, 0x8000, 0x510, 0x508,
    0x500, 0x4f8, 0x4f0, 0x4e8, 0x4e0, 0x4d8, 0x460, 0x450, 0x440, 0x400,
    0x3f8, 0x3f0, 0x3e8, 0x3e0, 0x3d8, 0x3d0, 0x3c8, 0x3c0, 0x3a0, 0x360,
    0x350, 0x320, 0x310, 0x2f8, 0x2e8, 0x2e0, 0x2d8, 0x2d0, 0x2c0, 0x2a8,
    0x2a0, 0x298, 0x1b0, 0x198, 0x190,
};
/* From here on they have no parent in the lists, and the always-on words below may need them. */
#define OFF_ROOTS 32 /* 0x310 */

static const uint32_t aon_off_words[HV_S2R_T8142_AON_OFF] = {
    0x4180, 0x4108, 0x40f8, 0x40d8, 0x40b8, 0x4080, 0x100, 0xf8, 0xf0, 0xe8,
    0xe0, 0xd8,
};

/* More of them, for after the coprocessors' last stop: word, and its parent if that is above. */
static const struct {
    uint32_t word;
    uint32_t parent;
} extra_words[HV_S2R_T8142_EXTRA] = {
    {0x518, 0x408}, {0x568, 0x520}, {0x1a0, 0}, {0x1a8, 0},
    {0x330, 0x2b0}, {0x328, 0x2b0}, {0x4f8, 0x3f0}, {0x500, 0x3f0},
    {0x3e8, 0x2d8}, {0x3f0, 0x2d8}, {0x2d8, 0}, {0x508, 0x400},
    {0x510, 0x400}, {0x3f8, 0x2e0}, {0x400, 0x2e0}, {0x2e0, 0},
};

/* Bits that make the power manager drop writes to some of the words: cleared, and left so. */
static const struct {
    uint32_t reg;
    uint32_t bit;
} ps_locks[] = {
    {0x17fe0, 12}, {0x17fe8, 10}, {0x17ff8, 17}, {0x17ff0, 28},
};

/* Words iBoot leaves ON without AUTO_ENABLE (Linux t8142_ps_boot_auto / t8142_ps_aon_boot_auto). */
static const uint32_t boot_auto_words[HV_S2R_T8142_BOOT_AUTO] = {
    0x118, 0x120, 0x138, 0x140, 0x170, 0x178, 0x180, 0x290, 0x2b8, 0x2c8,
    0x2d0, 0x2f0, 0x300, 0x308, 0x328, 0x348, 0x350, 0x358, 0x360, 0x368,
    0x390, 0x398, 0x3a0, 0x3a8, 0x410, 0x418, 0x430, 0x438, 0x440, 0x448,
    0x450, 0x458, 0x460, 0x468, 0x470, 0x478, 0x480, 0x488, 0x578, 0x598,
    0x5a0,
};

static const uint32_t aon_boot_auto_words[HV_S2R_T8142_AON_BOOT_AUTO] = {
    0x58, 0x60, 0x68, 0x70, 0x78, 0x88, 0x98, 0xa0, 0xa8, 0xc8,
    0xd0, 0xd8, 0xe0,
};

/* USB-C ports (72, 74, 76, 78), keyboard and trackpad (two), PMU bus, system controller (two). */
static const uint16_t wake_sources[] = {72, 74, 76, 78, 89, 108, 152, 168, 190};
/* clang-format on */

#define PS_PMP         0x598
#define PS_DISP_SYS    0x290
#define PS_DISP_FE     0x318
#define PS_DISP_CPU    0x10000
#define PS_DISP_ADMA   0x10068
#define PS_DCP_WR_DIS  0x17fdc
#define PS_DCP_WR_BIT  BIT32(6)
#define PWRGATE_BASE   0x380724000ULL
#define PWRGATE_DISP_0 (PWRGATE_BASE + 0x11ccULL)
#define PWRGATE_DISP_1 (PWRGATE_BASE + 0x11f0ULL)

/* Wake sources: a set bit masks.  The last word has twelve of them. */
#define WAKE_MASK(i)   (WAKE_BASE + 0x8 + 4 * (i))
#define WAKE_STATUS(i) (WAKE_BASE + 0x2c + 4 * (i))
#define WAKE_LAST      0xfffU

#define WD0_COUNT       (WDT_BASE + 0x0)
#define WD0_CTL         (WDT_BASE + 0xc)
#define WD1_COUNT       (WDT_BASE + 0x10)
#define WD2_COUNT       (WDT_BASE + 0x20)
#define WD2_BITE        (WDT_BASE + 0x24)
#define WD2_ALARM       (WDT_BASE + 0x28)
#define WD2_CTL         (WDT_BASE + 0x2c)
#define WD2_CTL_IRQ_STS BIT32(1)
#define WDT_HZ          24000000U
#define WDT_MAX_S       170U /* more does not fit the register */
#define WDT_PREPARE_S   120
#define WDT_LAST_S      5
#define AON_AP_DEADLINE (AON_MISC + 0x8)
#define AON_WDT         (AON_MISC + 0x2c)
#define AON_WDT_MASK    (3U << 4)
#define AON_WDT_WD2     BIT32(4)
#define AON_WDT_SLEEP   BIT32(5)

/* The PMU's SPMI controller: the second half of each bank is the controller's own events */
#define SPMI_STATUS     (SPMI_BASE + 0x200)
#define SPMI_RX_EMPTY   BIT32(30)
#define SPMI_TX_EMPTY   BIT32(14)
#define SPMI_CMD        (SPMI_BASE + 0x210)
#define SPMI_REPLY      (SPMI_BASE + 0x220)
#define SPMI_SRC_ENABLE (SPMI_BASE + 0x400)
#define SPMI_NOTIFY     (SPMI_BASE + 0x420)
#define SPMI_SRC_STATUS (SPMI_BASE + 0x600)
#define SPMI_EVENT      (SPMI_BASE + 0x620)
#define SPMI_A0_NOTIFY  (SPMI_A0_BASE + 0x420)
#define SPMI_DONE       BIT32(0)
#define SPMI_SRC_PMU    BIT32(2)
#define SPMI_ACTIVE     BIT32(15)
#define SPMI_FIFO_WORDS 8
#define SPMI_POLL_US    1000
#define SPMI_LATE_US    2000
#define NOTIFY_SLEEP    0x2000001U
#define NOTIFY_LAST     0x2000000U /* behind the commit: without the done event */

#define OP_EXT_WRITEL 0x30U
#define OP_EXT_READL  0x38U

#define PMU_SID         0xeU
#define PMU_RTC_CTL     0x2000
#define PMU_RTC_COUNTER 0x2002
#define PMU_RTC_COMPARE 0x2008
#define PMU_RTC_MASK    0x200e
#define PMU_STAGE       0xf801
#define PMU_STAGE_SLEEP 0x50
#define RTC_CTL_FIRED   0x02 /* write 1 to clear */
#define RTC_CTL_ARM     0x41

/* The way back, until Windows runs: what the alarm is early by. */
#define WAKE_MARGIN_S 2

uint32_t hv_s2r_t8142_alarm_seconds(uint64_t ms_left)
{
    uint64_t s = ms_left / 1000;

    if (ms_left == HV_S2R_T8142_NO_DEADLINE || s > HV_S2R_T8142_ALARM_MAX + WAKE_MARGIN_S)
        return HV_S2R_T8142_ALARM_MAX;
    if (s < HV_S2R_T8142_ALARM_MIN + WAKE_MARGIN_S)
        return 0;
    return (uint32_t)s - WAKE_MARGIN_S;
}

static void spmi_drain(const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < SPMI_FIFO_WORDS && !(rd(io, SPMI_STATUS) & SPMI_RX_EMPTY); i++)
        rd(io, SPMI_REPLY);
}

void hv_s2r_t8142_bus_drain(const struct hv_s2r_t8142_io *io)
{
    spmi_drain(io);
}

/* One exchange with the PMU, at most four bytes out or eight in.  0, or -1 with nothing to trust.
 */
static int pmu_xfer(const struct hv_s2r_t8142_io *io, uint32_t notify, uint16_t addr,
                    const uint8_t *out, uint8_t *in, unsigned int len)
{
    uint32_t op = (out ? OP_EXT_WRITEL : OP_EXT_READL) | (len - 1);
    uint32_t val;

    rd(io, SPMI_STATUS);
    wr(io, SPMI_NOTIFY, notify);
    wr(io, SPMI_CMD, op | PMU_SID << 8 | SPMI_ACTIVE | (uint32_t)addr << 16);
    if (out) {
        val = 0;
        for (unsigned int i = 0; i < len; i++)
            val |= (uint32_t)out[i] << (8 * i);
        wr(io, SPMI_CMD, val);
    }

    /* Not enabled it may never show, and the reply counts just as well. */
    if (notify & SPMI_DONE)
        (void)wait_for(io, SPMI_EVENT, SPMI_DONE, SPMI_DONE, SPMI_POLL_US);
    if (wait_for(io, SPMI_STATUS, SPMI_RX_EMPTY, 0, SPMI_POLL_US))
        return -1;
    wr(io, SPMI_EVENT, SPMI_DONE);

    val = rd(io, SPMI_REPLY);
    if ((val & 0xff) != op || ((val >> 8) & 0x7f) != PMU_SID || (out && !(val & SPMI_ACTIVE)))
        return -1;
    for (unsigned int i = 0; in && i < len; i++) {
        if (!(i % 4)) {
            if (rd(io, SPMI_STATUS) & SPMI_RX_EMPTY)
                return -1;
            val = rd(io, SPMI_REPLY);
        }
        in[i] = (uint8_t)(val >> (8 * (i % 4)));
    }
    return 0;
}

static int pmu_read(const struct hv_s2r_t8142_io *io, uint16_t addr, uint8_t *in, unsigned int len)
{
    return pmu_xfer(io, NOTIFY_SLEEP, addr, NULL, in, len);
}

static int pmu_write(const struct hv_s2r_t8142_io *io, uint32_t notify, uint16_t addr,
                     const uint8_t *out, unsigned int len)
{
    return pmu_xfer(io, notify, addr, out, NULL, len);
}

static int pmu_write8(const struct hv_s2r_t8142_io *io, uint32_t notify, uint16_t addr, uint8_t val)
{
    return pmu_write(io, notify, addr, &val, 1);
}

int hv_s2r_t8142_note(const struct hv_s2r_t8142_io *io, uint16_t addr, uint8_t val)
{
    return pmu_write8(io, NOTIFY_SLEEP, addr, val);
}

/* The PMU's latched event, which would hold its bus's wake source up. */
static void src_ack(const struct hv_s2r_t8142_io *io)
{
    if (rd(io, SPMI_SRC_STATUS) & SPMI_SRC_PMU)
        wr(io, SPMI_SRC_STATUS, SPMI_SRC_PMU);
}

void hv_s2r_t8142_watchdog(const struct hv_s2r_t8142_io *io, uint32_t seconds)
{
    if (seconds > WDT_MAX_S)
        seconds = WDT_MAX_S;
    wr(io, WD2_CTL, 0);
    /* While IRQ_EN is set the block ignores a new count: the disarm must land first. */
    (void)rd(io, WD2_CTL);
    wr(io, WD2_COUNT, 0);
    wr(io, WD2_ALARM, seconds * WDT_HZ);
    wr(io, WD2_CTL, 1);
}

uint32_t hv_s2r_t8142_woke_by(const struct hv_s2r_t8142_commit *c)
{
    uint32_t by = 0;

    for (unsigned int i = 0; i < COUNT_OF(wake_sources); i++)
        if (c->woke[wake_sources[i] / 32] & BIT32(wake_sources[i] % 32))
            by |= BIT32(i);
    return by;
}

static uint32_t wake_mask(unsigned int word)
{
    uint32_t mask = word == HV_S2R_T8142_WAKE_WORDS - 1 ? WAKE_LAST : UINT32_MAX;

    for (unsigned int i = 0; i < COUNT_OF(wake_sources); i++)
        if (wake_sources[i] / 32 == word)
            mask &= ~BIT32(wake_sources[i] % 32);
    return mask;
}

/* The alarm @seconds after prepare()'s clock read: seconds, behind two bytes of fraction. */
static void wake_in(struct hv_s2r_t8142_commit *c, uint32_t seconds)
{
    uint32_t at = (uint32_t)(c->clock[0] >> 16) + seconds;

    c->seconds = seconds;
    for (unsigned int i = 0; i < 4; i++)
        c->wake_at[i] = (uint8_t)(at >> (8 * i));
}

/* The PMU's clock, its alarm as it is, and the time to set it to. */
static int rtc_read(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    uint8_t clock[6];

    if (pmu_read(io, PMU_RTC_COMPARE, c->rtc_compare, 4) ||
        pmu_read(io, PMU_RTC_CTL, &c->rtc_ctl, 1) || pmu_read(io, PMU_RTC_MASK, &c->rtc_mask, 1) ||
        pmu_read(io, PMU_RTC_COUNTER, clock, 6))
        return -1;

    for (unsigned int i = 0; i < 6; i++)
        c->clock[0] |= (uint64_t)clock[i] << (8 * i);
    wake_in(c, c->seconds);
    return 0;
}

/* The domains that are on, and stay recorded as such, off. */
static void match(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < COUNT_OF(off_words); i++) {
        c->off[i] = rd(io, PS_BASE + off_words[i]);
        if (!PS_ACTUAL(c->off[i]))
            continue;
        ps_lower(io, PS_BASE + off_words[i]);
        c->off_lowered |= 1ULL << i;
    }
    for (unsigned int i = 0; i < COUNT_OF(aon_off_words); i++) {
        c->aon_off[i] = rd(io, PS_AON_BASE + aon_off_words[i]);
        if (!PS_ACTUAL(c->aon_off[i]))
            continue;
        ps_lower(io, PS_AON_BASE + aon_off_words[i]);
        c->aon_lowered |= BIT32(i);
    }
    for (unsigned int i = 0; i < COUNT_OF(off_words); i++)
        if ((c->off_lowered & (1ULL << i)) &&
            wait_for(io, PS_BASE + off_words[i], PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
            c->still_on++;
}

static uint64_t boot_auto_pa(unsigned int i)
{
    if (i < HV_S2R_T8142_BOOT_AUTO)
        return PS_BASE + boot_auto_words[i];
    return PS_AON_BASE + aon_boot_auto_words[i - HV_S2R_T8142_BOOT_AUTO];
}

/* Linux takes these back when a later step refuses; here nothing refuses after arm(). */
static void boot_auto(const struct hv_s2r_t8142_io *io)
{
    unsigned int n = HV_S2R_T8142_BOOT_AUTO + HV_S2R_T8142_AON_BOOT_AUTO;

    for (unsigned int i = 0; i < n; i++) {
        uint64_t pa = boot_auto_pa(i);
        uint32_t v = rd(io, pa);

        if ((v & PS_AUTO_ENABLE) || !(v & PS_TARGET) || !PS_ACTUAL(v))
            continue;
        wr(io, pa, v & ~PS_FLAGS);
        (void)rd(io, pa);
        wr(io, pa, (v & ~PS_FLAGS) | PS_AUTO_ENABLE);
    }
}

enum hv_s2r_t8142_refusal hv_s2r_t8142_prepare(struct hv_s2r_t8142_commit *c,
                                               const struct hv_s2r_t8142_io *io, uint32_t seconds)
{
    uint32_t val;

    *c = (struct hv_s2r_t8142_commit){.seconds = seconds, .alarm_ret = -1};
    if (!seconds)
        return HV_S2R_T8142_TOO_SHORT;

    val = rd(io, SPMI_STATUS);
    if ((val & (SPMI_RX_EMPTY | SPMI_TX_EMPTY)) != (SPMI_RX_EMPTY | SPMI_TX_EMPTY))
        return HV_S2R_T8142_BUS_BUSY;

    c->notify[0] = rd(io, SPMI_NOTIFY);
    c->notify[1] = rd(io, SPMI_A0_NOTIFY);
    if (rtc_read(c, io)) {
        /* A late reply would be taken for the next user's. */
        io->delay_us(io->ctx, SPMI_LATE_US);
        spmi_drain(io);
        wr(io, SPMI_EVENT, SPMI_DONE);
        wr(io, SPMI_NOTIFY, c->notify[0]);
        return HV_S2R_T8142_NO_PMU;
    }
    c->prepared = 1;

    c->wdt[0] = rd(io, WD0_CTL);
    c->wdt[1] = rd(io, WD2_ALARM);
    c->wdt[2] = rd(io, WD2_CTL);
    /* ESP_STAGE2 leaves AON_WDT bits 5:4 = 00 (no apple_wdt runs under Windows); route WD2
     * barks to reset (01) while prepare/commit/wake run, and restore on finish (aura#791). */
    c->wdt_aon = rd(io, AON_WDT);
    c->wdt_routed = 1;
    wr(io, AON_WDT, (c->wdt_aon & ~AON_WDT_MASK) | AON_WDT_WD2);
    hv_s2r_t8142_watchdog(io, WDT_PREPARE_S);
    return HV_S2R_T8142_OK;
}

void hv_s2r_t8142_arm(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    uint32_t val;

    if (!c->prepared || c->armed)
        return;

    /* Apply boot_auto after all refusal checks (ANS/PMP/dispext/SEP) so AUTO_ENABLE
     * cannot gate ANS or PMP underneath their readiness checks. */
    boot_auto(io);

    /*
     * Past the last refusal (SEP stop): write the PMU stage byte, clear ps_locks, and mask wakes.
     * Matches Linux's ordering so a refusal never leaves PMU_STAGE_SLEEP or cleared ps_locks.
     * Retry once with a drain so a late SPMI reply does not corrupt later transactions.
     */
    for (unsigned int tries = 0; tries < 2; tries++) {
        if (tries) {
            io->delay_us(io->ctx, SPMI_LATE_US);
            spmi_drain(io);
        }
        if (pmu_write8(io, NOTIFY_SLEEP, PMU_STAGE, PMU_STAGE_SLEEP) == 0)
            break;
    }

    for (unsigned int i = 0; i < COUNT_OF(ps_locks); i++) {
        val = rd(io, PS_BASE + ps_locks[i].reg);
        if (val & BIT32(ps_locks[i].bit))
            wr(io, PS_BASE + ps_locks[i].reg, val & ~BIT32(ps_locks[i].bit));
    }

    /* SLP_DDR: only for a sleep that keeps the DRAM up for something that runs on.  Linux clears
     * it when it takes the block over, and sets it for a USB port or a coprocessor alone. */
    val = rd(io, WAKE_BASE);
    if (val & BIT32(0))
        wr(io, WAKE_BASE, val & ~BIT32(0));

    for (unsigned int i = 0; i < HV_S2R_T8142_WAKE_WORDS; i++)
        c->wake_mask[i] = rd(io, WAKE_MASK(i));
    for (unsigned int i = 0; i < HV_S2R_T8142_WAKE_WORDS; i++)
        wr(io, WAKE_MASK(i), wake_mask(i));

    wr(io, WD0_COUNT, 0);
    wr(io, WD1_COUNT, 0);
    src_ack(io);
    wr(io, SPMI_NOTIFY, NOTIFY_SLEEP);
    wr(io, SPMI_A0_NOTIFY, NOTIFY_SLEEP);
    c->armed = 1;
}

void hv_s2r_t8142_match(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    if (!c->prepared)
        return;
    match(c, io);
}

void hv_s2r_t8142_extra_down(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    /*
     * Match Linux sleep_display_off(): once internal DCP CPU is off, clear dcp_dart
     * ps-wr-dis, write DISP_CPU retention words, and lower DISP_ADMA (left on by iBoot)
     * plus DISP_FE and DISP_SYS so DISP_SYS does not hold the sleep engine.  DISP_CPU is asked
     * for off too: taken from AUTO alone it goes back to its target, and the engine waits for
     * it with no timeout.
     */
    if (!PS_ACTUAL(rd(io, PS_BASE + PS_DISP_CPU))) {
        uint32_t wr_dis = rd(io, PS_BASE + PS_DCP_WR_DIS);
        if (wr_dis & PS_DCP_WR_BIT)
            wr(io, PS_BASE + PS_DCP_WR_DIS, wr_dis & ~PS_DCP_WR_BIT);
        c->disp_adma = rd(io, PS_BASE + PS_DISP_ADMA);
        if (PS_ACTUAL(c->disp_adma)) {
            ps_lower(io, PS_BASE + PS_DISP_ADMA);
            c->disp_adma_lowered = 1;
            if (wait_for(io, PS_BASE + PS_DISP_ADMA, PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
                c->still_on++;
        }
        uint32_t dcpu = rd(io, PS_BASE + PS_DISP_CPU);
        if (dcpu & PS_AUTO_ENABLE)
            wr(io, PS_BASE + PS_DISP_CPU, dcpu & ~(PS_AUTO_ENABLE | PS_FLAGS));
        wr(io, PWRGATE_DISP_0, 3);
        wr(io, PWRGATE_DISP_1, 0);
        ps_lower(io, PS_BASE + PS_DISP_CPU);
        if (wait_for(io, PS_BASE + PS_DISP_CPU, PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
            c->still_on++;
        if (PS_ACTUAL(rd(io, PS_BASE + PS_DISP_FE))) {
            ps_lower(io, PS_BASE + PS_DISP_FE);
            if (wait_for(io, PS_BASE + PS_DISP_FE, PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
                c->still_on++;
        }
        if (PS_ACTUAL(rd(io, PS_BASE + PS_DISP_SYS))) {
            ps_lower(io, PS_BASE + PS_DISP_SYS);
            if (wait_for(io, PS_BASE + PS_DISP_SYS, PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
                c->still_on++;
        }
    }

    for (unsigned int i = 0; i < COUNT_OF(extra_words); i++) {
        uint64_t pa = PS_BASE + extra_words[i].word;

        c->extra[i] = rd(io, pa);
        if (!PS_ACTUAL(c->extra[i]))
            continue;
        ps_lower(io, pa);
        c->extra_lowered |= BIT32(i);
        if (wait_for(io, pa, PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
            c->still_on++;
    }
}

void hv_s2r_t8142_pmp_down(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    c->pmp = rd(io, PS_BASE + PS_PMP);
    if (!PS_ACTUAL(c->pmp))
        return;
    ps_lower(io, PS_BASE + PS_PMP);
    c->pmp_lowered = 1;
    if (wait_for(io, PS_BASE + PS_PMP, PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
        c->still_on++;
}

void hv_s2r_t8142_last_watchdog(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    if (!c->wdt_routed)
        c->wdt_aon = rd(io, AON_WDT);
    c->wdt_marked = 1;
    wr(io, AON_WDT, (c->wdt_aon & ~AON_WDT_MASK) | AON_WDT_SLEEP);
    wr(io, WD0_CTL, 0);
    hv_s2r_t8142_watchdog(io, WDT_LAST_S);
    wr(io, AON_AP_DEADLINE, 0);
}

void hv_s2r_t8142_go(const struct hv_s2r_t8142_io *io)
{
    wr(io, S2R_TIMER, 1);
}

static int rtc_arm(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    uint8_t ctl;

    if (pmu_xfer(io, NOTIFY_LAST, PMU_RTC_CTL, NULL, &ctl, 1))
        return -1;
    c->alarm_touched = 1;
    if ((ctl & RTC_CTL_FIRED) &&
        pmu_write8(io, NOTIFY_LAST, PMU_RTC_CTL, RTC_CTL_ARM | RTC_CTL_FIRED))
        return -1;
    if (pmu_write(io, NOTIFY_LAST, PMU_RTC_COMPARE, c->wake_at, 4) ||
        pmu_write8(io, NOTIFY_LAST, PMU_RTC_MASK, 0))
        return -1;
    return pmu_write8(io, NOTIFY_LAST, PMU_RTC_CTL, RTC_CTL_ARM);
}

void hv_s2r_t8142_alarm_soon(struct hv_s2r_t8142_commit *c)
{
    if (c->prepared && c->seconds > HV_S2R_T8142_ALARM_MIN)
        wake_in(c, HV_S2R_T8142_ALARM_MIN);
}

int hv_s2r_t8142_alarm(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    /* There is no way back any more, so a failure gets a second go and is then only told. */
    for (unsigned int tries = 0; tries < 2 && c->alarm_ret; tries++) {
        if (tries)
            io->delay_us(io->ctx, SPMI_LATE_US);
        spmi_drain(io);
        c->alarm_ret = rtc_arm(c, io);
    }

    if (c->alarm_ret)
        return c->alarm_ret;

    src_ack(io);
    c->src_enable = rd(io, SPMI_SRC_ENABLE);
    c->wake_armed = 1;
    wr(io, SPMI_SRC_ENABLE, c->src_enable | SPMI_SRC_PMU);
    return 0;
}

static void wdt_unmark(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    if (c->wdt_marked) {
        if (c->wdt_routed)
            wr(io, AON_WDT, (c->wdt_aon & ~AON_WDT_MASK) | AON_WDT_WD2);
        else
            wr(io, AON_WDT, c->wdt_aon);
    }
    c->wdt_marked = 0;
}

void hv_s2r_t8142_woke(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < HV_S2R_T8142_WAKE_WORDS; i++)
        c->woke[i] = rd(io, WAKE_STATUS(i)) & ~wake_mask(i);
    wdt_unmark(c, io);
    hv_s2r_t8142_watchdog(io, WDT_PREPARE_S);
}

/* Disarmed last, and with the same write its event cleared, should it have come meanwhile. */
static int rtc_give_back(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    uint8_t ctl;

    if (pmu_write(io, NOTIFY_SLEEP, PMU_RTC_COMPARE, c->rtc_compare, 4) ||
        pmu_write8(io, NOTIFY_SLEEP, PMU_RTC_MASK, c->rtc_mask) ||
        pmu_read(io, PMU_RTC_CTL, &ctl, 1))
        return -1;
    ctl = (uint8_t)((c->rtc_ctl & ~RTC_CTL_FIRED) | (ctl & RTC_CTL_FIRED));
    return pmu_write8(io, NOTIFY_SLEEP, PMU_RTC_CTL, ctl);
}

static void back(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io, uint64_t pa,
                 uint32_t saved)
{
    if (!ps_restore(io, pa, saved))
        return;
    if (c->again_n < HV_S2R_T8142_AGAIN) {
        c->again_pa[c->again_n] = pa;
        c->again_saved[c->again_n++] = saved;
    } else if (!c->late++) {
        c->late_pa = pa;
    }
}

/* 7: in the order they were missed, which is parents first */
static void back_again(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < c->again_n; i++) {
        if (ps_restore(io, c->again_pa[i], c->again_saved[i])) {
            if (!c->late++)
                c->late_pa = c->again_pa[i];
        } else if (!c->slow++) {
            c->slow_pa = c->again_pa[i];
        }
    }
    c->again_n = 0;
}

static void off_back(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io,
                     unsigned int from, unsigned int to)
{
    for (unsigned int i = from; i-- > to;)
        if (c->off_lowered & (1ULL << i))
            back(c, io, PS_BASE + off_words[i], c->off[i]);
}

void hv_s2r_t8142_restore_early(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    if (!c->prepared || c->early_restored)
        return;
    c->early_restored = 1;

    if (c->pmp_lowered)
        back(c, io, PS_BASE + PS_PMP, c->pmp);
    for (unsigned int i = COUNT_OF(extra_words); i-- > 0;) {
        uint32_t parent = extra_words[i].parent;

        if (!(c->extra_lowered & BIT32(i)))
            continue;
        /* Match Linux t8142_extra_restore(): skip when parent is off without failing sleep. */
        if (parent && !PS_ACTUAL(rd(io, PS_BASE + parent)))
            continue;
        back(c, io, PS_BASE + extra_words[i].word, c->extra[i]);
    }
    if (c->disp_adma_lowered && PS_ACTUAL(rd(io, PS_BASE + PS_DISP_SYS)))
        back(c, io, PS_BASE + PS_DISP_ADMA, c->disp_adma);
}

void hv_s2r_t8142_restore_late(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    if (!c->prepared || c->late_restored)
        return;
    c->late_restored = 1;

    hv_s2r_t8142_restore_early(c, io);
    off_back(c, io, COUNT_OF(off_words), OFF_ROOTS);
    for (unsigned int i = COUNT_OF(aon_off_words); i-- > 0;)
        if (c->aon_lowered & BIT32(i))
            back(c, io, PS_AON_BASE + aon_off_words[i], c->aon_off[i]);
    off_back(c, io, OFF_ROOTS, 0);
    back_again(c, io);
}

void hv_s2r_t8142_finish(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io)
{
    if (!c->prepared)
        return;

    hv_s2r_t8142_restore_late(c, io);

    /* How long the sleep was, by the one clock that ran through it */
    c->clock_ret = -1;
    for (unsigned int tries = 0; tries < 2 && c->clock_ret; tries++) {
        uint8_t clock[6];

        spmi_drain(io);
        c->clock_ret = pmu_read(io, PMU_RTC_COUNTER, clock, 6);
        if (c->clock_ret) {
            io->delay_us(io->ctx, SPMI_LATE_US);
            continue;
        }
        c->clock[1] = 0;
        for (unsigned int i = 0; i < 6; i++)
            c->clock[1] |= (uint64_t)clock[i] << (8 * i);
    }
    spmi_drain(io);

    if (c->alarm_touched) {
        c->rtc_ret = -1;
        for (unsigned int tries = 0; tries < 2 && c->rtc_ret; tries++) {
            spmi_drain(io);
            c->rtc_ret = rtc_give_back(c, io);
            if (c->rtc_ret)
                io->delay_us(io->ctx, SPMI_LATE_US);
        }
        spmi_drain(io);
    }
    src_ack(io);
    if (c->wake_armed)
        wr(io, SPMI_SRC_ENABLE,
           (rd(io, SPMI_SRC_ENABLE) & ~SPMI_SRC_PMU) | (c->src_enable & SPMI_SRC_PMU));
    wr(io, SPMI_A0_NOTIFY, c->notify[1]);
    wr(io, SPMI_EVENT, SPMI_DONE);
    wr(io, SPMI_NOTIFY, c->notify[0]);
    if (c->armed) {
        for (unsigned int i = 0; i < HV_S2R_T8142_WAKE_WORDS; i++)
            wr(io, WAKE_MASK(i), c->wake_mask[i]);
    }

    wr(io, WD2_CTL, 0);
    (void)rd(io, WD2_CTL);
    if (c->wdt_routed) {
        wr(io, AON_WDT, c->wdt_aon);
        c->wdt_routed = 0;
    } else {
        wdt_unmark(c, io);
    }
    c->wdt_marked = 0;
    wr(io, WD2_COUNT, 0);
    wr(io, WD2_ALARM, c->wdt[2] ? c->wdt[1] : 0xffffffffU);
    if (!c->wdt[2]) {
        wr(io, WD2_BITE, 0xffffffffU);
        wr(io, WD2_CTL, WD2_CTL_IRQ_STS);
    }
    wr(io, WD2_CTL, c->wdt[2]);
    wr(io, WD0_COUNT, 0);
    wr(io, WD0_CTL, c->wdt[0]);
    c->prepared = 0;
}
