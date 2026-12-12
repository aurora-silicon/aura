/* SPDX-License-Identifier: GPL-2.0-only */
/* T8103 (M1) ATC PHY and display-crossbar DisplayPort Alt Mode bring-up.
 * Register sequences follow Linux drivers/phy/apple/atc.c and
 * drivers/mux/apple-display-crossbar.c. */

#include "atc_phy_t8103.h"
#include "malloc.h"
#include "string.h"

#include "../adt.h"
#include "../i2c.h"
#include "../kboot_atc.h"
#include "../pmgr.h"
#include "../soc.h"
#include "../tps6598x.h"
#include "../tunables.h"
#include "../utils.h"

#define ATC_T8103_TIMEOUT_US 10000

/* Core register offsets (relative to reg[3], e.g. 0x383000000 / 0x503000000) */
#define ACIOPHY_CFG0              0x08
#define ACIOPHY_CFG0_CMN_BIG      BIT(0)
#define ACIOPHY_CFG0_CMN_BIG_OV   BIT(1)
#define ACIOPHY_CFG0_CMN_SML      BIT(2)
#define ACIOPHY_CFG0_CMN_SML_OV   BIT(3)
#define ACIOPHY_CFG0_CMN_CLAMP_OV BIT(5)
#define ACIOPHY_CFG0_RX_SML_OV    GENMASK(9, 8)
#define ACIOPHY_CFG0_RX_BIG_OV    GENMASK(13, 12)
#define ACIOPHY_CFG0_RX_CLAMP_OV  GENMASK(17, 16)

#define ACIOPHY_LANE_MODE     0x48
#define ACIOPHY_LANE_MODE_RX0 GENMASK(2, 0)
#define ACIOPHY_LANE_MODE_TX0 GENMASK(5, 3)
#define ACIOPHY_LANE_MODE_RX1 GENMASK(8, 6)
#define ACIOPHY_LANE_MODE_TX1 GENMASK(11, 9)
#define LANE_MODE_USB3        1
#define LANE_MODE_DP          2

#define ACIOPHY_CROSSBAR                    0x4c
#define ACIOPHY_CROSSBAR_PROTO              GENMASK(4, 0)
#define ACIOPHY_CROSSBAR_PROTO_USB3_DP      0x10
#define ACIOPHY_CROSSBAR_PROTO_USB3_DP_SWAP 0x11
#define ACIOPHY_CROSSBAR_PROTO_DP           0x14
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA      GENMASK(16, 5)
#define ACIOPHY_CROSSBAR_DP_BOTH_PMA        BIT(17)

#define ACIOPHY_SLEEP_CTRL             0x1b0
#define ACIOPHY_SLEEP_CTRL_TX_BIG_OV   GENMASK(3, 2)
#define ACIOPHY_SLEEP_CTRL_TX_SML_OV   GENMASK(7, 6)
#define ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV GENMASK(11, 10)

#define AUS_UNK_A20              0x0a20
#define AUS_UNK_A20_TX_CAL_CODE  GENMASK(23, 20)
#define ACIOPHY_CMN_SHM_STS_REG0 0x0a74
#define ACIOPHY_CMN_CMD_READY    BIT(0)

#define AUSPLL_FSM_CTRL          0x1014
#define ACIOPHY_PLL_COMMON_CTRL  0x1028
#define ACIOPHY_PLL_WAIT_CMN_RDY BIT(24)

#define AUSPLL_APB_CMD_OV    0x2000
#define AUSPLL_APB_CMD_REQ   BIT(0)
#define AUSPLL_APB_CMD_ACK   BIT(1)
#define AUSPLL_APB_CMD_FIELD GENMASK(27, 3)
#define AUSPLL_APB_CMD_UNK28 BIT(28)

#define AUSPLL_FREQ_DESC_A 0x2080
#define AUSPLL_FREQ_DESC_B 0x2084
#define AUSPLL_FREQ_DESC_C 0x2088

#define AUSPLL_CLKOUT_MASTER    0x2200
#define AUSPLL_CLKOUT_PCLK_EN   BIT(2)
#define AUSPLL_CLKOUT_PCLK2_EN  BIT(4)
#define AUSPLL_CLKOUT_REFBUF_EN BIT(6)
#define AUSPLL_CLKOUT_DRVR_EN                                                                      \
    (AUSPLL_CLKOUT_PCLK_EN | AUSPLL_CLKOUT_PCLK2_EN | AUSPLL_CLKOUT_REFBUF_EN)
#define AUSPLL_CLKOUT_DIV       0x2208
#define AUSPLL_CLKOUT_REFBUF_DI GENMASK(20, 16)
#define AUSPLL_BGR              0x2214
#define AUSPLL_BGR_CTRL_AVAIL   BIT(0)
#define AUSPLL_CLKOUT_DTC_VREG  0x2220
#define AUSPLL_DTC_VREG_BYPASS  BIT(7)
#define AUSPLL_FREQ_CFG         0x2224
#define AUSPLL_FREQ_REFCLK      GENMASK(1, 0)

#define CIO3PLL_CLK_CTRL      0x2a00
#define CIO3PLL_CLK_PCLK_EN   BIT(1)
#define CIO3PLL_CLK_REFCLK_EN BIT(5)

#define ACIOPHY_TX_DP_CTRL0     0x7000
#define DP_PMA_BYTECLK_RESET    BIT(0)
#define DP_MAC_DIV20_CLK_SEL    BIT(1)
#define DPTXPHY_PMA_LANE_RST_N  BIT(2)
#define DPTXPHY_PMA_LANE_RST_OV BIT(3)
#define DPTX_PCLK1_SEL          GENMASK(6, 4)
#define DPTX_PCLK2_SEL          GENMASK(9, 7)
#define DPRX_PCLK_SEL           GENMASK(12, 10)
#define DPTX_PCLK1_EN           BIT(13)
#define DPTX_PCLK2_EN           BIT(14)
#define DPRX_PCLK_EN            BIT(15)
#define ACIOPHY_DP_PCLK_STAT    0x7044
#define ACIOPHY_AUSPLL_LOCK     BIT(3)

#define LN0_RX_TOP 0x9000
#define LN0_RX_SHM 0xb000
#define LN0_TX_SHM 0xd000
#define LN1_RX_TOP 0x10000
#define LN1_RX_SHM 0x12000
#define LN1_TX_SHM 0x14000

#define LN_RX_TOP_PMAFSM         0x0010
#define LN_RX_TOP_PMAFSM_PCS_OV  BIT(0)
#define LN_RX_TOP_PMAFSM_PCS_REQ BIT(9)
#define LN_RX_TOP_RX_TXMODE      0x00f0
#define LN_RX_TXMODE             BIT(0)

#define LN_RX_SHM_CTLE0  0x00
#define LN_RX_SHM_AFE1   0x04
#define LN_RX_SHM_DFE10  0x28
#define LN_RX_SHM_DFE11  0x2c
#define LN_RX_SHM_DFE12  0x30
#define LN_RX_SHM_DFE13  0x34
#define LN_RX_SHM_SAVOS  0x48
#define LN_RX_SHM_TX17   0x4c
#define LN_RX_SHM_TX18   0x50
#define LN_RX_SHM_TERM19 0x54
#define LN_RX_SHM_VREF22 0x60

#define LN_TX_SHM_CFG0   0x00
#define LN_TX_SHM_CFG1   0x04
#define LN_TX_SHM_IMP0   0x08
#define LN_TX_SHM_IMP2   0x10
#define LN_TX_SHM_IMP3   0x14
#define LN_TX_SHM_LDOCLK 0x24

#define ATCPHY_POWER_CTRL     0x20000
#define ATCPHY_POWER_STAT     0x20004
#define ATCPHY_PWR_SLEEP_SML  BIT(0)
#define ATCPHY_PWR_SLEEP_BIG  BIT(1)
#define ATCPHY_PWR_CLAMP_EN   BIT(2)
#define ATCPHY_PWR_APB_RST_N  BIT(3)
#define ATCPHY_PWR_PHY_RST_N  BIT(4)
#define ATCPHY_MISC           0x20008
#define ATCPHY_MISC_RESET_N   BIT(0)
#define ATCPHY_MISC_LANE_SWAP BIT(2)

/* LPDPTX AUX registers (relative to reg[20], e.g. 0x383050000 / 0x503050000) */
#define LPDPTX_AUX_CTRL      0x0000
#define LPDPTX_AUX_LDO_CTRL  0x0008
#define LPDPTX_AUX_MARGIN    0x000c
#define LPDPTX_AUX_SHM_CTRL0 0x0204
#define LPDPTX_AUX_SHM_CTRL1 0x0208
#define LPDPTX_AUX_CONTROL   0x4000

/* T8103 display crossbar registers (atc{0,1}-dpxbar) */
#define XBAR_WR_DPTX_CLK_EN 0x000
#define XBAR_WR_N_CLK_EN    0x004
#define XBAR_WR_UNK_EN      0x008
#define XBAR_RD_PCLK1_EN    0x020
#define XBAR_RD_N_CLK_EN    0x028
#define XBAR_RD_UNK_EN      0x02c
#define XBAR_OUT_PCLK1_EN   0x040
#define XBAR_OUT_N_CLK_EN   0x048
#define XBAR_OUT_UNK_EN     0x04c
#define XBAR_DISPEXT_EN     0x050
#define XBAR_MUX_CTRL       0x060
#define XBAR_ATC_EN         0x070
#define XBAR_UNK_TUNABLE    0xc00
#define XBAR_ATC_DPPHY      BIT(8)
#define XBAR_MUX_DPPHY_MASK (GENMASK(23, 20) | GENMASK(11, 8))

/* CD321x DATA_STATUS bits beyond shared TPS6598X_DATA_* */
#define CD321X_DATA_DP_SINK BIT(9)

struct dp_lr_cfg {
    u16 mhz;
    u16 freq_target;
    u16 frac_den;
    u16 frac_num;
    u8 pclk_div;
    u8 lfclk_ctrl;
    u8 vclk_op_div;
    bool vreg_bypass;
    bool ldoclk_bypass;
    bool txa_div2;
};

static const struct dp_lr_cfg dp_lr_table[] = {
    {1620, 0x21c, 0x0000, 0x0000, 0x13, 0x5, 0x2, true, true, true},
    {2700, 0x1c2, 0x3ffe, 0x1fff, 0x09, 0x5, 0x2, true, true, false},
    {5400, 0x1c2, 0x3ffe, 0x1fff, 0x04, 0x5, 0x0, true, true, false},
    {8100, 0x2a3, 0x3ffc, 0x2ffd, 0x04, 0x6, 0x0, false, false, false},
};

struct atc_t8103_phy {
    char path[32];
    u32 port;
    u64 axi2af;
    u64 core;
    u64 lpdptx;
    u64 xbar;
    bool swap;
    bool two_lane;
    bool active;
    bool xbar_selected;
    int link_rate_idx;
};

static int t8103_probe_hpm_once(tps6598x_dev_t *tps, bool *swap, bool *two_lane, bool *done)
{
    u32 status = 0, ds = 0;

    if (tps6598x_read_status(tps, &status, &ds) < 0) {
        *done = true;
        return -1;
    }
    if (!(status & TPS6598X_STATUS_PLUG_PRESENT)) {
        *done = true;
        return -1;
    }
    if (ds & (TPS6598X_DATA_USB4_CONNECTION | TPS6598X_DATA_TBT_CONNECTION | CD321X_DATA_DP_SINK)) {
        *done = true;
        return -1;
    }
    if (ds & TPS6598X_DATA_DP_CONNECTION) {
        if (swap)
            *swap = !!(status & TPS6598X_STATUS_PLUG_UPSIDE_DOWN);
        if (two_lane)
            *two_lane = !!(ds & TPS6598X_DATA_USB3_CONNECTION);
        *done = true;
        return 0;
    }
    return -1;
}

static int t8103_probe_hpm(u32 port, bool *swap, bool *two_lane)
{
    char hpm_path[48];
    snprintf(hpm_path, sizeof(hpm_path), "/arm-io/i2c0/hpmBusManager/hpm%u", port);
    if (adt_path_offset(adt, hpm_path) < 0)
        return -1;

    i2c_dev_t *i2c = i2c_init("/arm-io/i2c0");
    if (!i2c)
        return -1;

    tps6598x_dev_t *tps = tps6598x_init_i2c(hpm_path, i2c);
    if (!tps) {
        i2c_shutdown(i2c);
        return -1;
    }

    (void)tps6598x_powerup(tps);

    int ret = -1;
    for (int attempt = 0; attempt < 80; attempt++) {
        bool done = false;
        ret = t8103_probe_hpm_once(tps, swap, two_lane, &done);
        if (ret == 0 || done)
            break;
        mdelay(25);
    }

    tps6598x_shutdown(tps);
    i2c_shutdown(i2c);
    return ret;
}

int atc_t8103_find_dp_port(void)
{
    i2c_dev_t *i2c = i2c_init("/arm-io/i2c0");
    if (!i2c)
        return -1;

    tps6598x_dev_t *tps[2] = {NULL, NULL};
    bool done[2] = {true, true};
    for (u32 port = 0; port < 2; port++) {
        char hpm_path[48];
        snprintf(hpm_path, sizeof(hpm_path), "/arm-io/i2c0/hpmBusManager/hpm%u", port);
        if (adt_path_offset(adt, hpm_path) < 0)
            continue;
        tps[port] = tps6598x_init_i2c(hpm_path, i2c);
        if (tps[port]) {
            (void)tps6598x_powerup(tps[port]);
            done[port] = false;
        }
    }

    int found = -1;
    bool swap = false, two_lane = false;
    for (int attempt = 0; attempt < 80 && found < 0; attempt++) {
        bool any_pending = false;
        for (u32 port = 0; port < 2; port++) {
            if (done[port] || !tps[port])
                continue;
            if (!t8103_probe_hpm_once(tps[port], &swap, &two_lane, &done[port])) {
                found = (int)port;
                break;
            }
            if (!done[port])
                any_pending = true;
        }
        if (found >= 0 || !any_pending)
            break;
        mdelay(25);
    }

    for (u32 port = 0; port < 2; port++)
        if (tps[port])
            tps6598x_shutdown(tps[port]);
    i2c_shutdown(i2c);

    if (found >= 0)
        printf("ATC%d: USB-C DP Alt Mode detected (%u-lane, reversed=%d)\n", found,
               two_lane ? 2 : 4, swap);
    return found;
}

static bool dp_lane_active(const atc_t8103_phy_t *phy, int lane)
{
    if (!phy->two_lane)
        return true;
    return phy->swap ? (lane == 0) : (lane == 1);
}

static void xbar_link_down(atc_t8103_phy_t *phy)
{
    if (!phy->xbar_selected)
        return;
    clear32(phy->xbar + XBAR_DISPEXT_EN, BIT(0));
    clear32(phy->xbar + XBAR_WR_DPTX_CLK_EN, BIT(0));
    clear32(phy->xbar + XBAR_RD_PCLK1_EN, BIT(0));
    clear32(phy->xbar + XBAR_OUT_PCLK1_EN, XBAR_ATC_DPPHY);
    udelay(1);
    set32(phy->xbar + XBAR_WR_N_CLK_EN, BIT(0));
    set32(phy->xbar + XBAR_RD_N_CLK_EN, BIT(0));
    set32(phy->xbar + XBAR_OUT_N_CLK_EN, XBAR_ATC_DPPHY);
}

static void xbar_link_up(atc_t8103_phy_t *phy)
{
    if (!phy->xbar_selected)
        return;
    clear32(phy->xbar + XBAR_WR_N_CLK_EN, BIT(0));
    clear32(phy->xbar + XBAR_RD_N_CLK_EN, BIT(0));
    clear32(phy->xbar + XBAR_OUT_N_CLK_EN, XBAR_ATC_DPPHY);
    udelay(1);
    set32(phy->xbar + XBAR_WR_DPTX_CLK_EN, BIT(0));
    set32(phy->xbar + XBAR_RD_PCLK1_EN, BIT(0));
    set32(phy->xbar + XBAR_OUT_PCLK1_EN, XBAR_ATC_DPPHY);
    set32(phy->xbar + XBAR_ATC_EN, XBAR_ATC_DPPHY);
    set32(phy->xbar + XBAR_DISPEXT_EN, BIT(0));
    /* T8103 crossbar cycle-slip quirk */
    clear32(phy->xbar + XBAR_RD_PCLK1_EN, BIT(0));
    udelay(10);
    set32(phy->xbar + XBAR_RD_PCLK1_EN, BIT(0));
}

static void xbar_select_dispext0(atc_t8103_phy_t *phy)
{
    read32(phy->xbar + XBAR_UNK_TUNABLE);
    write32(phy->xbar + XBAR_UNK_TUNABLE, 0);
    read32(phy->xbar + XBAR_UNK_TUNABLE);

    set32(phy->xbar + XBAR_OUT_N_CLK_EN, XBAR_ATC_DPPHY);
    clear32(phy->xbar + XBAR_OUT_UNK_EN, XBAR_ATC_DPPHY);
    clear32(phy->xbar + XBAR_OUT_PCLK1_EN, XBAR_ATC_DPPHY);
    clear32(phy->xbar + XBAR_ATC_EN, XBAR_ATC_DPPHY);

    /* Select dispext0,0 (mux state 0) for DPPHY */
    mask32(phy->xbar + XBAR_MUX_CTRL, XBAR_MUX_DPPHY_MASK, 0);

    clear32(phy->xbar + XBAR_WR_N_CLK_EN, BIT(0));
    clear32(phy->xbar + XBAR_RD_N_CLK_EN, BIT(0));
    clear32(phy->xbar + XBAR_OUT_N_CLK_EN, XBAR_ATC_DPPHY);
    udelay(1);
    set32(phy->xbar + XBAR_WR_UNK_EN, BIT(0));
    set32(phy->xbar + XBAR_RD_UNK_EN, BIT(0));
    set32(phy->xbar + XBAR_OUT_UNK_EN, XBAR_ATC_DPPHY);
    set32(phy->xbar + XBAR_WR_DPTX_CLK_EN, BIT(0));
    set32(phy->xbar + XBAR_RD_PCLK1_EN, BIT(0));
    set32(phy->xbar + XBAR_OUT_PCLK1_EN, XBAR_ATC_DPPHY);
    set32(phy->xbar + XBAR_ATC_EN, XBAR_ATC_DPPHY);
    set32(phy->xbar + XBAR_DISPEXT_EN, BIT(0));

    clear32(phy->xbar + XBAR_RD_PCLK1_EN, BIT(0));
    udelay(10);
    set32(phy->xbar + XBAR_RD_PCLK1_EN, BIT(0));

    phy->xbar_selected = true;
}

static int auspll_apb_cmd(atc_t8103_phy_t *phy, u32 cmd)
{
    u64 reg = phy->core + AUSPLL_APB_CMD_OV;
    u32 val = read32(reg);
    val &= ~AUSPLL_APB_CMD_FIELD;
    val |= FIELD_PREP(AUSPLL_APB_CMD_FIELD, cmd) | AUSPLL_APB_CMD_REQ | AUSPLL_APB_CMD_UNK28;
    write32(reg, val);
    int ret = poll32(reg, AUSPLL_APB_CMD_ACK, AUSPLL_APB_CMD_ACK, ATC_T8103_TIMEOUT_US);
    clear32(reg, AUSPLL_APB_CMD_REQ);
    return ret;
}

static void dp_configure_lane(atc_t8103_phy_t *phy, int lane, const struct dp_lr_cfg *cfg)
{
    u64 tx = phy->core + (lane ? LN1_TX_SHM : LN0_TX_SHM);
    u64 rx = phy->core + (lane ? LN1_RX_SHM : LN0_RX_SHM);
    u64 rt = phy->core + (lane ? LN1_RX_TOP : LN0_RX_TOP);

    set32(tx + LN_TX_SHM_LDOCLK, BIT(13) | BIT(12));
    udelay(10);
    set32(tx + LN_TX_SHM_LDOCLK, BIT(15) | BIT(14));
    udelay(10);
    if (cfg->ldoclk_bypass) {
        set32(tx + LN_TX_SHM_LDOCLK, BIT(9) | BIT(8));
        udelay(10);
        set32(tx + LN_TX_SHM_LDOCLK, BIT(11) | BIT(10));
        udelay(10);
    } else {
        clear32(tx + LN_TX_SHM_LDOCLK, BIT(9) | BIT(8));
        udelay(10);
        clear32(tx + LN_TX_SHM_LDOCLK, BIT(11) | BIT(10));
        udelay(10);
    }

    set32(tx + LN_TX_SHM_CFG0, BIT(6) | BIT(3) | BIT(2));
    clear32(tx + LN_TX_SHM_CFG0, BIT(5));
    set32(tx + LN_TX_SHM_CFG0, BIT(4));

    if (cfg->txa_div2)
        set32(tx + LN_TX_SHM_CFG1, BIT(9));
    else
        clear32(tx + LN_TX_SHM_CFG1, BIT(9));
    set32(tx + LN_TX_SHM_CFG1, BIT(8) | BIT(23) | BIT(22));
    clear32(tx + LN_TX_SHM_CFG1, BIT(11));
    set32(tx + LN_TX_SHM_CFG1, BIT(10));

    mask32(tx + LN_TX_SHM_IMP0, GENMASK(23, 20), FIELD_PREP(GENMASK(23, 20), 0xf));
    set32(tx + LN_TX_SHM_IMP0, BIT(19));

    u32 cal = FIELD_GET(AUS_UNK_A20_TX_CAL_CODE, read32(phy->core + AUS_UNK_A20));
    mask32(tx + LN_TX_SHM_IMP0, GENMASK(18, 1), FIELD_PREP(GENMASK(18, 1), (1U << cal) - 1));
    set32(tx + LN_TX_SHM_IMP0, BIT(0));

    mask32(tx + LN_TX_SHM_IMP2, GENMASK(20, 0), BIT(0) | BIT(19));
    mask32(tx + LN_TX_SHM_IMP3, GENMASK(25, 0),
           BIT(0) | BIT(11) | BIT(13) | BIT(15) | BIT(22) | BIT(24));

    clear32(tx + LN_TX_SHM_IMP0, BIT(30));
    set32(tx + LN_TX_SHM_IMP0, BIT(29));

    /* RXA-as-TX pair */
    clear32(rx + LN_RX_SHM_AFE1, BIT(30));
    set32(rx + LN_RX_SHM_AFE1, BIT(29));
    udelay(10);
    set32(rx + LN_RX_SHM_AFE1, BIT(30));

    set32(rx + LN_RX_SHM_DFE12, BIT(24) | BIT(25));
    mask32(rx + LN_RX_SHM_SAVOS, GENMASK(29, 25), FIELD_PREP(GENMASK(29, 25), cal));
    set32(rx + LN_RX_SHM_SAVOS, BIT(30));
    mask32(rx + LN_RX_SHM_TERM19, GENMASK(27, 25), FIELD_PREP(GENMASK(27, 25), 3));
    clear32(rx + LN_RX_SHM_DFE10, GENMASK(31, 27));
    set32(rx + LN_RX_SHM_DFE13, BIT(15));
    clear32(rx + LN_RX_SHM_SAVOS, BIT(21));
    set32(rx + LN_RX_SHM_SAVOS, BIT(22));
    clear32(rx + LN_RX_SHM_TERM19, BIT(21));
    set32(rx + LN_RX_SHM_TERM19, BIT(22));

    set32(rx + LN_RX_SHM_VREF22, BIT(30) | BIT(31));
    mask32(rx + LN_RX_SHM_VREF22, GENMASK(29, 28) | GENMASK(14, 13) | GENMASK(11, 7),
           FIELD_PREP(GENMASK(29, 28), 3) | FIELD_PREP(GENMASK(14, 13), 2) |
               FIELD_PREP(GENMASK(11, 7), 0x18));
    set32(rx + LN_RX_SHM_VREF22, BIT(15) | BIT(12) | BIT(18) | BIT(19) | BIT(16) | BIT(17));
    udelay(10);
    clear32(rx + LN_RX_SHM_VREF22, BIT(16));
    set32(rx + LN_RX_SHM_VREF22, BIT(17));
    udelay(10);

    clear32(rx + LN_RX_SHM_DFE13, BIT(0) | BIT(2));
    set32(rx + LN_RX_SHM_DFE13, BIT(1) | BIT(3));
    clear32(rx + LN_RX_SHM_DFE12, BIT(30));
    set32(rx + LN_RX_SHM_DFE12, BIT(31));
    clear32(rx + LN_RX_SHM_SAVOS, BIT(23));
    set32(rx + LN_RX_SHM_SAVOS, BIT(24));

    set32(rt + LN_RX_TOP_RX_TXMODE, LN_RX_TXMODE);

    if (cfg->txa_div2)
        set32(rx + LN_RX_SHM_TERM19, BIT(28));
    else
        clear32(rx + LN_RX_SHM_TERM19, BIT(28));
    set32(rx + LN_RX_SHM_TERM19, BIT(29));
    clear32(rx + LN_RX_SHM_TERM19, BIT(30));
    set32(rx + LN_RX_SHM_TERM19, BIT(31));
    clear32(rx + LN_RX_SHM_DFE12, BIT(28));
    set32(rx + LN_RX_SHM_DFE12, BIT(29));

    mask32(rx + LN_RX_SHM_TX17, GENMASK(30, 15), BIT(20) | BIT(22) | BIT(27) | BIT(30));
    mask32(rx + LN_RX_SHM_TX18, GENMASK(22, 0),
           BIT(4) | BIT(7) | BIT(11) | BIT(14) | BIT(17) | BIT(22));

    set32(rx + LN_RX_SHM_DFE11, BIT(25) | BIT(26));
    udelay(10);
    set32(rx + LN_RX_SHM_DFE11, BIT(23) | BIT(24));
    udelay(10);
    mask32(rx + LN_RX_SHM_DFE10, GENMASK(31, 27), FIELD_PREP(GENMASK(31, 27), 0xa));
    set32(rx + LN_RX_SHM_DFE13, BIT(15));
    udelay(10);

    set32(rx + LN_RX_SHM_TERM19, BIT(23) | BIT(24));
    udelay(10);
    set32(rx + LN_RX_SHM_CTLE0, BIT(20) | BIT(21));
    clear32(rx + LN_RX_SHM_DFE12, BIT(22));
    set32(rx + LN_RX_SHM_DFE12, BIT(23));
}

static void dp_stop_lane(atc_t8103_phy_t *phy, int lane)
{
    u64 tx = phy->core + (lane ? LN1_TX_SHM : LN0_TX_SHM);
    u64 rx = phy->core + (lane ? LN1_RX_SHM : LN0_RX_SHM);

    set32(tx + LN_TX_SHM_IMP0, BIT(30) | BIT(29));
    clear32(tx + LN_TX_SHM_CFG1, BIT(23));
    set32(tx + LN_TX_SHM_CFG1, BIT(22) | BIT(11) | BIT(10));
    clear32(tx + LN_TX_SHM_CFG0, BIT(3));
    set32(tx + LN_TX_SHM_CFG0, BIT(2));

    clear32(tx + LN_TX_SHM_LDOCLK, BIT(11));
    set32(tx + LN_TX_SHM_LDOCLK, BIT(10));
    udelay(10);
    clear32(tx + LN_TX_SHM_LDOCLK, BIT(9));
    set32(tx + LN_TX_SHM_LDOCLK, BIT(8));
    udelay(10);
    clear32(tx + LN_TX_SHM_LDOCLK, BIT(15));
    set32(tx + LN_TX_SHM_LDOCLK, BIT(14));
    udelay(10);
    clear32(tx + LN_TX_SHM_LDOCLK, BIT(13));
    set32(tx + LN_TX_SHM_LDOCLK, BIT(12));
    udelay(10);

    clear32(rx + LN_RX_SHM_CTLE0, BIT(20));
    set32(rx + LN_RX_SHM_CTLE0, BIT(21));
    set32(rx + LN_RX_SHM_TERM19, BIT(30) | BIT(31));
    udelay(10);
    clear32(rx + LN_RX_SHM_TERM19, BIT(23));
    set32(rx + LN_RX_SHM_TERM19, BIT(24));
    udelay(10);
    clear32(rx + LN_RX_SHM_DFE11, BIT(23));
    set32(rx + LN_RX_SHM_DFE11, BIT(24));
    udelay(10);
    clear32(rx + LN_RX_SHM_DFE11, BIT(25));
    set32(rx + LN_RX_SHM_DFE11, BIT(26));
    udelay(10);
    clear32(rx + LN_RX_SHM_VREF22, BIT(18));
    set32(rx + LN_RX_SHM_VREF22, BIT(19));
    udelay(10);
    set32(rx + LN_RX_SHM_DFE12, BIT(22) | BIT(23));
    clear32(rx + LN_RX_SHM_AFE1, BIT(30));
    set32(rx + LN_RX_SHM_AFE1, BIT(29));
    clear32(rx + LN_RX_SHM_DFE12, BIT(24));
    set32(rx + LN_RX_SHM_DFE12, BIT(25));
}

static int dp_stop_link(atc_t8103_phy_t *phy)
{
    if (phy->link_rate_idx < 0)
        return 0;
    set32(phy->core + ACIOPHY_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);
    for (int lane = 0; lane < 2; lane++)
        if (dp_lane_active(phy, lane))
            dp_stop_lane(phy, lane);
    clear32(phy->core + AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_DRVR_EN);
    int ret = auspll_apb_cmd(phy, 3);
    int err =
        poll32(phy->core + ACIOPHY_DP_PCLK_STAT, ACIOPHY_AUSPLL_LOCK, 0, ATC_T8103_TIMEOUT_US);
    phy->link_rate_idx = -1;
    return ret ? ret : err;
}

static int apply_tunables(atc_t8103_phy_t *phy)
{
    static const struct {
        const char *name;
        u32 offset;
        u32 span;
    } common[] = {
        {"tunable_ATC_FABRIC", 0x45000, 0x4000},  {"tunable_USB_ACIOPHY_TOP", 0x0, 0x4000},
        {"tunable_AUS_CMN_SHM", 0xa00, 0x4000},   {"tunable_AUS_CMN_TOP", 0x800, 0x4000},
        {"tunable_AUSPLL_CORE", 0x2200, 0x4000},  {"tunable_AUSPLL_TOP", 0x2000, 0x4000},
        {"tunable_CIO3PLL_CORE", 0x2a00, 0x4000}, {"tunable_CIO3PLL_TOP", 0x2800, 0x4000},
    };
    static const struct {
        const char *name;
        u32 offset;
    } usb_lane[2][4] = {
        {
            {"tunable_USB_LN0_AUSPMA_TX_TOP", 0xc000},
            {"tunable_USB_LN0_AUSPMA_RX_TOP", 0x9000},
            {"tunable_USB_LN0_AUSPMA_RX_SHM", 0xb000},
            {"tunable_USB_LN0_AUSPMA_RX_EQ", 0xa000},
        },
        {
            {"tunable_USB_LN1_AUSPMA_TX_TOP", 0x13000},
            {"tunable_USB_LN1_AUSPMA_RX_TOP", 0x10000},
            {"tunable_USB_LN1_AUSPMA_RX_SHM", 0x12000},
            {"tunable_USB_LN1_AUSPMA_RX_EQ", 0x11000},
        },
    };

    kboot_atc_apply_t8103_fuses(phy->port, phy->core);
    if (tunables_apply_compact_addr(phy->path, "tunable_ATC0AXI2AF", phy->axi2af, 0x4000) < 0)
        return -1;
    for (size_t i = 0; i < ARRAY_SIZE(common); i++) {
        if (tunables_apply_compact_addr(phy->path, common[i].name, phy->core + common[i].offset,
                                        common[i].span) < 0)
            return -1;
    }

    int lane0 = phy->swap ? 1 : 0;
    int lane1 = phy->swap ? 0 : 1;
    if (phy->two_lane) {
        for (size_t i = 0; i < 4; i++) {
            if (tunables_apply_compact_addr(phy->path, usb_lane[lane0][i].name,
                                            phy->core + usb_lane[lane0][i].offset, 0x1000) < 0)
                return -1;
        }
        const char *dp_name =
            lane1 ? "tunable_DP_LN1_AUSPMA_TX_TOP" : "tunable_DP_LN0_AUSPMA_TX_TOP";
        if (tunables_apply_compact_addr(phy->path, dp_name, phy->core + (lane1 ? 0x13000 : 0xc000),
                                        0x1000) < 0)
            return -1;
    } else {
        const char *first = lane0 ? "tunable_DP_LN1_AUSPMA_TX_TOP" : "tunable_DP_LN0_AUSPMA_TX_TOP";
        const char *second =
            lane1 ? "tunable_DP_LN1_AUSPMA_TX_TOP" : "tunable_DP_LN0_AUSPMA_TX_TOP";
        if (tunables_apply_compact_addr(phy->path, first, phy->core + (lane0 ? 0x13000 : 0xc000),
                                        0x1000) < 0 ||
            tunables_apply_compact_addr(phy->path, second, phy->core + (lane1 ? 0x13000 : 0xc000),
                                        0x1000) < 0)
            return -1;
    }
    return 0;
}

int atc_t8103_phy_activate(atc_t8103_phy_t *phy)
{
    if (!phy)
        return -1;
    if (phy->active)
        return 0;

    char drd_path[32], xbar_path[32];
    snprintf(drd_path, sizeof(drd_path), "/arm-io/usb-drd%u", phy->port);
    snprintf(xbar_path, sizeof(xbar_path), "/arm-io/atc%u-dpxbar", phy->port);
    if (pmgr_adt_power_enable(phy->path) < 0 || pmgr_adt_power_enable(drd_path) < 0) {
        printf("ATC%u: failed to power on %s / %s\n", phy->port, phy->path, drd_path);
        return -1;
    }
    (void)pmgr_adt_power_enable(xbar_path);

    /* Power on ATC PHY core */
    set32(phy->core + ATCPHY_MISC, ATCPHY_MISC_RESET_N);
    set32(phy->core + ATCPHY_POWER_CTRL, ATCPHY_PWR_SLEEP_SML);
    if (poll32(phy->core + ATCPHY_POWER_STAT, ATCPHY_PWR_SLEEP_SML, ATCPHY_PWR_SLEEP_SML, 100000)) {
        printf("ATC%u: small sleep wakeup timeout\n", phy->port);
        return -1;
    }
    set32(phy->core + ATCPHY_POWER_CTRL, ATCPHY_PWR_SLEEP_BIG);
    if (poll32(phy->core + ATCPHY_POWER_STAT, ATCPHY_PWR_SLEEP_BIG, ATCPHY_PWR_SLEEP_BIG, 100000)) {
        printf("ATC%u: big sleep wakeup timeout\n", phy->port);
        return -1;
    }
    clear32(phy->core + ATCPHY_POWER_CTRL, ATCPHY_PWR_CLAMP_EN);
    set32(phy->core + ATCPHY_POWER_CTRL, ATCPHY_PWR_APB_RST_N);

    if (apply_tunables(phy) < 0) {
        printf("ATC%u: failed to apply tunables\n", phy->port);
        return -1;
    }

    /* Post-tunable T8103 wake sequence */
    set32(phy->core + AUSPLL_FSM_CTRL, 0x1fe000);
    set32(phy->core + AUSPLL_APB_CMD_OV, AUSPLL_APB_CMD_UNK28);
    set32(phy->core + ACIOPHY_CFG0, ACIOPHY_CFG0_CMN_SML_OV);
    udelay(10);
    set32(phy->core + ACIOPHY_CFG0, ACIOPHY_CFG0_CMN_BIG_OV);
    udelay(10);
    set32(phy->core + ACIOPHY_CFG0, ACIOPHY_CFG0_CMN_CLAMP_OV);
    udelay(10);
    mask32(phy->core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_SML_OV,
           FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_SML_OV, 3));
    udelay(10);
    mask32(phy->core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_BIG_OV,
           FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_BIG_OV, 3));
    udelay(10);
    mask32(phy->core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV,
           FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV, 3));
    udelay(10);
    mask32(phy->core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG_OV, FIELD_PREP(ACIOPHY_CFG0_RX_BIG_OV, 3));
    udelay(10);
    mask32(phy->core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SML_OV, FIELD_PREP(ACIOPHY_CFG0_RX_SML_OV, 3));
    udelay(10);
    mask32(phy->core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP_OV,
           FIELD_PREP(ACIOPHY_CFG0_RX_CLAMP_OV, 3));
    udelay(10);

    /* Enable DP AUX channel */
    set32(phy->core + ACIOPHY_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RST_N | DPTXPHY_PMA_LANE_RST_OV);
    mask32(phy->core + ACIOPHY_TX_DP_CTRL0, DPRX_PCLK_SEL | DPTX_PCLK1_SEL | DPTX_PCLK2_SEL,
           FIELD_PREP(DPRX_PCLK_SEL, 1) | FIELD_PREP(DPTX_PCLK1_SEL, 1) |
               FIELD_PREP(DPTX_PCLK2_SEL, 1));
    set32(phy->core + ACIOPHY_TX_DP_CTRL0, DPRX_PCLK_EN | DPTX_PCLK1_EN | DPTX_PCLK2_EN);
    set32(phy->core + ACIOPHY_PLL_COMMON_CTRL, ACIOPHY_PLL_WAIT_CMN_RDY);

    set32(phy->lpdptx + LPDPTX_AUX_CONTROL, 0x04);
    set32(phy->lpdptx + LPDPTX_AUX_CONTROL, 0x01);
    udelay(10);
    set32(phy->lpdptx + LPDPTX_AUX_CONTROL, 0x02);
    udelay(10);
    clear32(phy->lpdptx + LPDPTX_AUX_CONTROL, 0x04 | 0x10 | 0x400);
    mask32(phy->lpdptx + LPDPTX_AUX_CONTROL, GENMASK(9, 5), FIELD_PREP(GENMASK(9, 5), 0x16));
    set32(phy->lpdptx + LPDPTX_AUX_LDO_CTRL, 0x1c00);
    mask32(phy->lpdptx + LPDPTX_AUX_SHM_CTRL1, GENMASK(22, 20), FIELD_PREP(GENMASK(22, 20), 5));
    set32(phy->lpdptx + LPDPTX_AUX_SHM_CTRL1, BIT(19));
    clear32(phy->lpdptx + LPDPTX_AUX_MARGIN, BIT(5));
    clear32(phy->lpdptx + LPDPTX_AUX_CTRL, BIT(4));
    set32(phy->lpdptx + LPDPTX_AUX_SHM_CTRL0, BIT(15));
    mask32(phy->lpdptx + LPDPTX_AUX_CTRL, GENMASK(25, 22), FIELD_PREP(GENMASK(25, 22), 3));
    mask32(phy->lpdptx + LPDPTX_AUX_MARGIN, GENMASK(10, 6), FIELD_PREP(GENMASK(10, 6), 12));

    /* Enable CIO3PLL clocks and configure DP lanes */
    set32(phy->core + CIO3PLL_CLK_CTRL, CIO3PLL_CLK_PCLK_EN | CIO3PLL_CLK_REFCLK_EN);

    u32 lm0 = dp_lane_active(phy, 0) ? LANE_MODE_DP : LANE_MODE_USB3;
    u32 lm1 = dp_lane_active(phy, 1) ? LANE_MODE_DP : LANE_MODE_USB3;
    mask32(phy->core + ACIOPHY_LANE_MODE,
           ACIOPHY_LANE_MODE_RX0 | ACIOPHY_LANE_MODE_TX0 | ACIOPHY_LANE_MODE_RX1 |
               ACIOPHY_LANE_MODE_TX1,
           FIELD_PREP(ACIOPHY_LANE_MODE_RX0, lm0) | FIELD_PREP(ACIOPHY_LANE_MODE_TX0, lm0) |
               FIELD_PREP(ACIOPHY_LANE_MODE_RX1, lm1) | FIELD_PREP(ACIOPHY_LANE_MODE_TX1, lm1));

    u32 proto = phy->two_lane ? (phy->swap ? ACIOPHY_CROSSBAR_PROTO_USB3_DP_SWAP
                                           : ACIOPHY_CROSSBAR_PROTO_USB3_DP)
                              : ACIOPHY_CROSSBAR_PROTO_DP;
    u32 single_pma = (!phy->two_lane && !phy->swap) ? 0x100 : 0x008;
    bool both_pma = !phy->two_lane && !phy->swap;
    bool set_swap = phy->two_lane && phy->swap;

    mask32(phy->core + ACIOPHY_CROSSBAR,
           ACIOPHY_CROSSBAR_PROTO | ACIOPHY_CROSSBAR_DP_SINGLE_PMA | ACIOPHY_CROSSBAR_DP_BOTH_PMA,
           FIELD_PREP(ACIOPHY_CROSSBAR_PROTO, proto) |
               FIELD_PREP(ACIOPHY_CROSSBAR_DP_SINGLE_PMA, single_pma) |
               (both_pma ? ACIOPHY_CROSSBAR_DP_BOTH_PMA : 0));
    if (set_swap)
        set32(phy->core + ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);
    else
        clear32(phy->core + ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);

    for (int lane = 0; lane < 2; lane++) {
        u64 pma = phy->core + (lane ? LN1_RX_TOP : LN0_RX_TOP) + LN_RX_TOP_PMAFSM;
        if (dp_lane_active(phy, lane)) {
            set32(pma, LN_RX_TOP_PMAFSM_PCS_OV);
            udelay(10);
            clear32(pma, LN_RX_TOP_PMAFSM_PCS_REQ);
        } else {
            clear32(pma, LN_RX_TOP_PMAFSM_PCS_OV);
            udelay(10);
        }
    }

    set32(phy->core + ATCPHY_POWER_CTRL, ATCPHY_PWR_PHY_RST_N);

    /* Route dispext0,0 to this port's dpphy in atc{N}-dpxbar */
    xbar_select_dispext0(phy);

    phy->active = true;
    phy->link_rate_idx = -1;
    printf("ATC%u: T8103 DP PHY activated (%u-lane, reversed=%d)\n", phy->port,
           phy->two_lane ? 2 : 4, phy->swap);
    return 0;
}

int atc_t8103_phy_set_link_rate(atc_t8103_phy_t *phy, u32 link_rate_mhz)
{
    if (!phy || !phy->active)
        return -1;
    xbar_link_down(phy);
    if (!link_rate_mhz)
        return 0;

    int idx = -1;
    for (size_t i = 0; i < ARRAY_SIZE(dp_lr_table); i++) {
        if (dp_lr_table[i].mhz == link_rate_mhz) {
            idx = (int)i;
            break;
        }
    }
    if (idx < 0)
        return -1;
    if (phy->link_rate_idx == idx)
        return 0;

    if (poll32(phy->core + ACIOPHY_CMN_SHM_STS_REG0, ACIOPHY_CMN_CMD_READY, ACIOPHY_CMN_CMD_READY,
               ATC_T8103_TIMEOUT_US)) {
        printf("ATC%u: CMN_SHM_STS_REG0 CMD_READY timeout\n", phy->port);
        return -1;
    }

    const struct dp_lr_cfg *cfg = &dp_lr_table[idx];
    phy->link_rate_idx = -1;

    clear32(phy->core + AUSPLL_FREQ_CFG, AUSPLL_FREQ_REFCLK);
    write32(phy->core + AUSPLL_FREQ_DESC_A,
            FIELD_PREP(GENMASK(9, 0), cfg->freq_target) | FIELD_PREP(GENMASK(17, 14), 8) |
                FIELD_PREP(GENMASK(21, 18), 3) | FIELD_PREP(GENMASK(25, 22), 8) |
                FIELD_PREP(GENMASK(29, 26), 7));
    mask32(phy->core + AUSPLL_FREQ_DESC_B, GENMASK(27, 0),
           FIELD_PREP(GENMASK(13, 0), cfg->frac_den) | FIELD_PREP(GENMASK(27, 14), cfg->frac_num));
    mask32(phy->core + AUSPLL_FREQ_DESC_C, GENMASK(22, 0),
           FIELD_PREP(GENMASK(13, 9), cfg->pclk_div) | FIELD_PREP(GENMASK(15, 14), 1) |
               FIELD_PREP(GENMASK(19, 16), cfg->lfclk_ctrl) |
               FIELD_PREP(GENMASK(21, 20), cfg->vclk_op_div) | BIT(22));
    mask32(phy->core + AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_REFBUF_DI,
           FIELD_PREP(AUSPLL_CLKOUT_REFBUF_DI, 7));
    if (cfg->vreg_bypass)
        set32(phy->core + AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);
    else
        clear32(phy->core + AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);
    set32(phy->core + AUSPLL_BGR, AUSPLL_BGR_CTRL_AVAIL);
    set32(phy->core + AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_DRVR_EN);

    if (auspll_apb_cmd(phy, 0) < 0) {
        printf("ATC%u: AUSPLL start command failed\n", phy->port);
        return -1;
    }
    if (poll32(phy->core + ACIOPHY_DP_PCLK_STAT, ACIOPHY_AUSPLL_LOCK, ACIOPHY_AUSPLL_LOCK,
               ATC_T8103_TIMEOUT_US)) {
        printf("ATC%u: AUSPLL lock timeout\n", phy->port);
        return -1;
    }
    if (auspll_apb_cmd(phy, 0x2800) < 0) {
        printf("ATC%u: AUSPLL post-lock command failed\n", phy->port);
        return -1;
    }

    for (int lane = 0; lane < 2; lane++)
        if (dp_lane_active(phy, lane))
            dp_configure_lane(phy, lane, cfg);

    clear32(phy->core + ACIOPHY_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET | DP_MAC_DIV20_CLK_SEL);
    phy->link_rate_idx = idx;
    printf("ATC%u: DP link rate set to %u MHz\n", phy->port, link_rate_mhz);
    return 0;
}

int atc_t8103_phy_set_route(atc_t8103_phy_t *phy, bool enable)
{
    if (!phy || !phy->active)
        return -1;
    if (enable) {
        mdelay(10);
        xbar_link_up(phy);
    } else {
        xbar_link_down(phy);
    }
    return 0;
}

int atc_t8103_phy_deactivate(atc_t8103_phy_t *phy)
{
    if (!phy)
        return -1;
    if (!phy->active)
        return 0;
    xbar_link_down(phy);
    (void)dp_stop_link(phy);
    phy->active = false;
    return 0;
}

u32 atc_t8103_phy_dcp_output(const atc_t8103_phy_t *phy)
{
    return phy ? phy->port : 0;
}

u32 atc_t8103_phy_max_lanes(const atc_t8103_phy_t *phy)
{
    return (phy && phy->two_lane) ? 2 : 4;
}

atc_t8103_phy_t *atc_t8103_phy_init(const char *path)
{
    int trace[8], xbar_trace[8];
    int node = adt_path_offset_trace(adt, path, trace);
    if (node < 0 || chip_id != T8103 || !adt_is_compatible(adt, node, "atc-phy,t8103"))
        return NULL;

    u32 port = 0;
    if (ADT_GETPROP(adt, node, "instance", &port) < 0 || port > 1)
        return NULL;

    char xbar_path[32];
    snprintf(xbar_path, sizeof(xbar_path), "/arm-io/atc%u-dpxbar", port);
    int xbar_node = adt_path_offset_trace(adt, xbar_path, xbar_trace);
    if (xbar_node < 0 || !adt_is_compatible(adt, xbar_node, "atc-dpxbar,t8103"))
        return NULL;

    u64 axi2af = 0, core = 0, lpdptx = 0, xbar = 0;
    if (adt_get_reg(adt, trace, "reg", 1, &axi2af, NULL) < 0 ||
        adt_get_reg(adt, trace, "reg", 3, &core, NULL) < 0 ||
        adt_get_reg(adt, trace, "reg", 20, &lpdptx, NULL) < 0 ||
        adt_get_reg(adt, xbar_trace, "reg", 0, &xbar, NULL) < 0)
        return NULL;

    bool swap = false, two_lane = false;
    if (t8103_probe_hpm(port, &swap, &two_lane) < 0)
        return NULL;

    atc_t8103_phy_t *phy = calloc(1, sizeof(*phy));
    if (!phy)
        return NULL;

    strncpy(phy->path, path, sizeof(phy->path) - 1);
    phy->port = port;
    phy->axi2af = axi2af;
    phy->core = core;
    phy->lpdptx = lpdptx;
    phy->xbar = xbar;
    phy->swap = swap;
    phy->two_lane = two_lane;
    phy->link_rate_idx = -1;
    return phy;
}

void atc_t8103_phy_shutdown(atc_t8103_phy_t *phy)
{
    free(phy);
}
