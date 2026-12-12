/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#include <assert.h>
#include <string.h>

#include "kboot_atc.h"
#include "adt.h"
#include "boot_options.h"
#include "devicetree.h"
#include "dockchannel_uart.h"
#include "malloc.h"
#include "pmgr.h"
#include "utils.h"

#include "libfdt/libfdt.h"

#define MAX_ATC_DEVS 8

#define CIO3PLL_DCO_NCTRL            0x2a38
#define CIO3PLL_DCO_COARSEBIN_EFUSE0 GENMASK(6, 0)
#define CIO3PLL_DCO_COARSEBIN_EFUSE1 GENMASK(23, 17)

#define CIO3PLL_FRACN_CAN             0x2aa4
#define CIO3PLL_DLL_CAL_START_CAPCODE GENMASK(18, 17)

#define CIO3PLL_DTC_VREG        0x2a20
#define CIO3PLL_DTC_VREG_ADJUST GENMASK(16, 14)

#define AUS_COMMON_SHIM_BLK_VREG 0x0a04
#define AUS_VREG_TRIM            GENMASK(6, 2)

#define AUSPLL_DCO_EFUSE_SPARE         0x222c
#define AUSPLL_RODCO_ENCAP_EFUSE       GENMASK(10, 9)
#define AUSPLL_RODCO_BIAS_ADJUST_EFUSE GENMASK(14, 12)

#define AUSPLL_FRACN_CAN         0x22a4
#define AUSPLL_DLL_START_CAPCODE GENMASK(18, 17)

#define AUSPLL_CLKOUT_DTC_VREG 0x2220
#define AUSPLL_DTC_VREG_ADJUST GENMASK(16, 14)
#define AUSPLL_DTC_VREG_BYPASS BIT(7)

#define AUSPMA_RX_TOP_PMAFSM_RX_CTRL                     0x480
#define AUSPMA_RX_TOP_PMAFSM_RX_CTRL_EQ_CDRLOCK_ON_START BIT(1)

struct atc_tunable {
    u32 offset : 24;
    u32 size : 8;
    u32 mask;
    u32 value;
} PACKED;
static_assert(sizeof(struct atc_tunable) == 12, "Invalid atc_tunable size");

struct adt_tunable_info {
    char adt_name[32];
    char fdt_name[31];
    u32 reg_offset;
    u32 reg_size;
    bool required;
};

struct atc_fuse_info {
    u64 fuse_addr;
    u8 fuse_bit;
    u8 fuse_len;
    u32 reg_offset;
    u32 reg_mask;
};

struct atc_fuse_hw {
    const char *compatible;
    s32 port; /* -1 for don't care */
    const struct atc_fuse_info *fuses;
    size_t n_fuses;
};

static const struct adt_tunable_info atc_tunables[] = {
    /* global tunables applied after power on or reset */
    {"tunable_ATC0AXI2AF", "apple,tunable-axi2af", 0x0, 0x4000, true},
    {"tunable_ATC_FABRIC", "apple,tunable-common-b", 0x45000, 0x4000, true},
    {"tunable_USB_ACIOPHY_TOP", "apple,tunable-common-b", 0x0, 0x4000, true},
    {"tunable_AUS_CMN_SHM", "apple,tunable-common-b", 0xa00, 0x4000, true},
    {"tunable_AUS_CMN_TOP", "apple,tunable-common-b", 0x800, 0x4000, true},
    {"tunable_AUSPLL_CORE", "apple,tunable-common-b", 0x2200, 0x4000, true},
    {"tunable_AUSPLL_TOP", "apple,tunable-common-b", 0x2000, 0x4000, true},
    {"tunable_CIO3PLL_CORE", "apple,tunable-common-b", 0x2a00, 0x4000, true},
    {"tunable_CIO3PLL_TOP", "apple,tunable-common-b", 0x2800, 0x4000, true},
    {"tunable_CIO_CIO3PLL_TOP", "apple,tunable-common-b", 0x2800, 0x4000, false},
    /* lane-specific tunables applied after a cable is connected */
    {"tunable_DP_LN0_AUSPMA_TX_TOP", "apple,tunable-lane0-dp", 0xc000, 0x1000, true},
    {"tunable_DP_LN1_AUSPMA_TX_TOP", "apple,tunable-lane1-dp", 0x13000, 0x1000, true},
    {"tunable_USB_LN0_AUSPMA_TX_TOP", "apple,tunable-lane0-usb", 0xc000, 0x1000, true},
    {"tunable_USB_LN0_AUSPMA_RX_TOP", "apple,tunable-lane0-usb", 0x9000, 0x1000, true},
    {"tunable_USB_LN0_AUSPMA_RX_SHM", "apple,tunable-lane0-usb", 0xb000, 0x1000, true},
    {"tunable_USB_LN0_AUSPMA_RX_EQ", "apple,tunable-lane0-usb", 0xa000, 0x1000, true},
    {"tunable_USB_LN1_AUSPMA_TX_TOP", "apple,tunable-lane1-usb", 0x13000, 0x1000, true},
    {"tunable_USB_LN1_AUSPMA_RX_TOP", "apple,tunable-lane1-usb", 0x10000, 0x1000, true},
    {"tunable_USB_LN1_AUSPMA_RX_SHM", "apple,tunable-lane1-usb", 0x12000, 0x1000, true},
    {"tunable_USB_LN1_AUSPMA_RX_EQ", "apple,tunable-lane1-usb", 0x11000, 0x1000, true},
    {"tunable_CIO_LN0_AUSPMA_TX_TOP", "apple,tunable-lane0-cio", 0xc000, 0x1000, true},
    {"tunable_CIO_LN0_AUSPMA_RX_TOP", "apple,tunable-lane0-cio", 0x9000, 0x1000, true},
    {"tunable_CIO_LN0_AUSPMA_RX_SHM", "apple,tunable-lane0-cio", 0xb000, 0x1000, true},
    {"tunable_CIO_LN0_AUSPMA_RX_EQ", "apple,tunable-lane0-cio", 0xa000, 0x1000, true},
    {"tunable_CIO_LN1_AUSPMA_TX_TOP", "apple,tunable-lane1-cio", 0x13000, 0x1000, true},
    {"tunable_CIO_LN1_AUSPMA_RX_TOP", "apple,tunable-lane1-cio", 0x10000, 0x1000, true},
    {"tunable_CIO_LN1_AUSPMA_RX_SHM", "apple,tunable-lane1-cio", 0x12000, 0x1000, true},
    {"tunable_CIO_LN1_AUSPMA_RX_EQ", "apple,tunable-lane1-cio", 0x11000, 0x1000, true},
};

static const struct adt_tunable_info atc_tunables_t8122[] = {
    {"tunable_ATC0AXI2AF", "apple,tunable-axi2af", 0x0, 0x8000, true},
    {"tunable_ATC_FABRIC", "apple,tunable-common-b", 0x44000, 0x4000, true},

    {"tunable_CIO3PLL_CORE", "apple,tunable-common-b", 0x2a00, 0x200, true},
    {"tunable_CIO3PLL_TOP", "apple,tunable-common-b", 0x2800, 0x200, true},
    {"tunable_ACIOPHY_LANE_USBC0", "apple,tunable-common-b", 0x5000, 0x1000, true},
    {"tunable_ACIOPHY_PLL_TOP", "apple,tunable-common-b", 0x1000, 0x4000, true},
    {"tunable_ACIOPHY_TOP", "apple,tunable-common-b", 0x0, 0x4000, true},

    {"tunable_AUSCMN_DIG", "apple,tunable-common-b", 0x800, 0x200, true},
    {"tunable_AUSPLL_CORE", "apple,tunable-common-b", 0x2200, 0x4000, true},
    //{"tunable_AUX_SHM", "apple,tunable-common-b", 0x0, 0x0, true}, // TODO: offset?
    {"tunable_AUX_TOP", "apple,tunable-common-b", 0x16000, 0x4000, true},
    {"tunable_AUSCMN_SHM", "apple,tunable-common-b", 0xa00, 0x200, true},
    {"tunable_CLKMON_CFG", "apple,tunable-common-b", 0x2600, 0x100, false},
    {"tunable_CIO_SHIM", "apple,tunable-common-b", 0x4000, 0x4000, true},

    {"tunable_LN0_RX_TOP_USB_DFLT", "apple,tunable-lane0-usb", 0x9000, 0x1000, true},
    {"tunable_LN0_RX_TOP_USB_EQA", "apple,tunable-lane0-usb", 0x9000, 0x1000, false},
    {"tunable_LN0_RX_EQ_USB_EQA", "apple,tunable-lane0-usb", 0xa000, 0x1000, true},
    {"tunable_LN0_RX_SHM_USB_DFLT", "apple,tunable-lane0-usb", 0xb000, 0x1000, true},
    {"tunable_LN0_TX_TOP_USB_DFLT", "apple,tunable-lane0-usb", 0xc000, 0x1000, true},
    {"tunable_LN0_TX_SHM_USB_DFLT", "apple,tunable-lane0-usb", 0xd000, 0x1000, true},
    {"tunable_LN0_RX_TOP_CIO_DFLT", "apple,tunable-lane0-cio", 0x9000, 0x1000, true},
    {"tunable_LN0_RX_EQ_CIO_EQA", "apple,tunable-lane0-cio", 0xa000, 0x1000, true},
    {"tunable_LN0_RX_SHM_CIO_DFLT", "apple,tunable-lane0-cio", 0xb000, 0x1000, true},
    {"tunable_LN0_TX_TOP_CIO_DFLT", "apple,tunable-lane0-cio", 0xc000, 0x1000, true},
    {"tunable_LN0_TX_SHM_CIO_DFLT", "apple,tunable-lane0-cio", 0xd000, 0x1000, true},

    {"tunable_LN1_RX_TOP_USB_DFLT", "apple,tunable-lane1-usb", 0x10000, 0x1000, true},
    {"tunable_LN1_RX_TOP_USB_EQA", "apple,tunable-lane1-usb", 0x10000, 0x1000, false},
    {"tunable_LN1_RX_EQ_USB_EQA", "apple,tunable-lane1-usb", 0x11000, 0x1000, true},
    {"tunable_LN1_RX_SHM_USB_DFLT", "apple,tunable-lane1-usb", 0x12000, 0x1000, true},
    {"tunable_LN1_TX_TOP_USB_DFLT", "apple,tunable-lane1-usb", 0x13000, 0x1000, true},
    {"tunable_LN1_TX_SHM_USB_DFLT", "apple,tunable-lane1-usb", 0x14000, 0x1000, true},
    {"tunable_LN1_RX_TOP_CIO_DFLT", "apple,tunable-lane1-cio", 0x10000, 0x1000, true},
    {"tunable_LN1_RX_EQ_CIO_EQA", "apple,tunable-lane1-cio", 0x11000, 0x1000, true},
    {"tunable_LN1_RX_SHM_CIO_DFLT", "apple,tunable-lane1-cio", 0x12000, 0x1000, true},
    {"tunable_LN1_TX_TOP_CIO_DFLT", "apple,tunable-lane1-cio", 0x13000, 0x1000, true},
    {"tunable_LN1_TX_SHM_CIO_DFLT", "apple,tunable-lane1-cio", 0x14000, 0x1000, true},
};

/*
 * T8132 has separate AXI, LIOA, fabric and common-configuration banks. Keep
 * their lists apart: the Linux PHY must not map the intervening display
 * crossbar, nor apply the fabric list through its smaller core resource.
 */
static const struct adt_tunable_info atc_tunables_t8132_usb3[] = {
    {"tunable_ATCAXI2AF", "apple,tunable-usb3-axi2af", 0, 0x8000, true},
    {"tunable_ATCAXI2AF_WR_DIS", "apple,tunable-usb3-axi2af", 0, 0x8000, true},
    {"tunable_ATCAXI2AF_LOCK_LOCK", "apple,tunable-usb3-axi2af", 0, 0x8000, true},
    {"tunable_ATCAXI2AF_LIOA_IOA", "apple,tunable-usb3-lioa", 0, 0x4000, true},
    {"tunable_ATC_FABRIC", "apple,tunable-usb3-fabric", 0, 0x4000, true},
    {"tunable_ATC_COMMON_CFG", "apple,tunable-usb3-config", 0, 0x4000, true},
    {"tunable_AUSCMN_DIG", "apple,tunable-usb3-common", 0x800, 0x200, true},
    {"tunable_AUSPLL_CORE", "apple,tunable-usb3-common", 0x2200, 0x4000, true},
    {"tunable_CIO3PLL_CORE", "apple,tunable-usb3-common", 0x2a00, 0x200, true},
    {"tunable_CIO3PLL_TOP", "apple,tunable-usb3-common", 0x2800, 0x200, true},
    {"tunable_ACIOPHY_LANE_USBC0", "apple,tunable-usb3-common", 0x5000, 0x1000, true},
    {"tunable_ACIOPHY_PLL_TOP", "apple,tunable-usb3-common", 0x1000, 0x4000, true},
    {"tunable_ACIOPHY_TOP", "apple,tunable-usb3-common", 0, 0x4000, true},
    {"tunable_AUSCMN_SHM", "apple,tunable-usb3-efuse", 0xa00, 0x200, true},
    {"tunable_CLKMON_CFG", "apple,tunable-usb3-efuse", 0x2600, 0x100, true},
    {"tunable_LN0_RX_TOP_USB_DFLT", "apple,tunable-lane0-usb", 0x9000, 0x1000, true},
    {"tunable_LN0_RX_TOP_USB_EQA", "apple,tunable-lane0-usb", 0x9000, 0x1000, false},
    {"tunable_LN0_RX_EQ_USB_EQA", "apple,tunable-lane0-usb", 0xa000, 0x1000, true},
    {"tunable_LN0_RX_SHM_USB_DFLT", "apple,tunable-lane0-usb", 0xb000, 0x1000, true},
    {"tunable_LN0_TX_TOP_USB_DFLT", "apple,tunable-lane0-usb", 0xc000, 0x1000, true},
    {"tunable_LN0_TX_SHM_USB_DFLT", "apple,tunable-lane0-usb", 0xd000, 0x1000, true},
    {"tunable_LN1_RX_TOP_USB_DFLT", "apple,tunable-lane1-usb", 0x10000, 0x1000, true},
    {"tunable_LN1_RX_TOP_USB_EQA", "apple,tunable-lane1-usb", 0x10000, 0x1000, false},
    {"tunable_LN1_RX_EQ_USB_EQA", "apple,tunable-lane1-usb", 0x11000, 0x1000, true},
    {"tunable_LN1_RX_SHM_USB_DFLT", "apple,tunable-lane1-usb", 0x12000, 0x1000, true},
    {"tunable_LN1_TX_TOP_USB_DFLT", "apple,tunable-lane1-usb", 0x13000, 0x1000, true},
    {"tunable_LN1_TX_SHM_USB_DFLT", "apple,tunable-lane1-usb", 0x14000, 0x1000, true},
};

/* Optional for USB3-only: the USB half of multifunction mode also needs AUX. */
static const struct adt_tunable_info atc_tunable_t8132_usb3_dp = {
    "tunable_AUX_TOP", "apple,tunable-usb3-dp", 0x16000, 0x4000, true,
};

static const struct adt_tunable_info atc_tunables_t8130[] = {
    {"tunable_ATC0AXI2AF", "apple,tunable-axi2af", 0, 0x8000, true},
    {"tunable_USB2PHY_REG_DFLT", "apple,tunable-usb2phy-reg-dflt", 0, 0x4000, true},
    {"tunable_ATC_FABRIC", "apple,tunable-common-b", 0x44000, 0x4000, true},
    {"tunable_CIO3PLL_CORE", "apple,tunable-common-b", 0x2a00, 0x200, true},
    {"tunable_CIO3PLL_TOP", "apple,tunable-common-b", 0x2800, 0x200, true},
    {"tunable_ACIOPHY_LANE_USBC0", "apple,tunable-common-b", 0x5000, 0x1000, true},
    {"tunable_ACIOPHY_PLL_TOP", "apple,tunable-common-b", 0x1000, 0x4000, true},
    {"tunable_ACIOPHY_TOP", "apple,tunable-common-b", 0, 0x4000, true},
    {"tunable_AUSCMN_DIG", "apple,tunable-common-b", 0x800, 0x200, true},
    {"tunable_AUSPLL_CORE", "apple,tunable-common-b", 0x2200, 0x4000, true},
    {"tunable_AUX_TOP", "apple,tunable-common-b", 0x16000, 0x4000, true},
    {"tunable_AUSCMN_SHM", "apple,tunable-common-b", 0xa00, 0x200, true},
    {"tunable_CLKMON_CFG", "apple,tunable-common-b", 0x2600, 0x100, false},
    {"tunable_CIO_SHIM", "apple,tunable-common-b", 0x4000, 0x4000, false},
    {"tunable_LN0_RX_TOP_USB_DFLT", "apple,tunable-lane0-usb", 0x9000, 0x1000, true},
    {"tunable_LN0_RX_EQ_USB_EQA", "apple,tunable-lane0-usb", 0xa000, 0x1000, true},
    {"tunable_LN0_RX_SHM_USB_DFLT", "apple,tunable-lane0-usb", 0xb000, 0x1000, true},
    {"tunable_LN0_TX_TOP_USB_DFLT", "apple,tunable-lane0-usb", 0xc000, 0x1000, true},
    {"tunable_LN0_TX_SHM_USB_DFLT", "apple,tunable-lane0-usb", 0xd000, 0x1000, true},
    {"tunable_LN1_RX_TOP_USB_DFLT", "apple,tunable-lane1-usb", 0x10000, 0x1000, true},
    {"tunable_LN1_RX_EQ_USB_EQA", "apple,tunable-lane1-usb", 0x11000, 0x1000, true},
    {"tunable_LN1_RX_SHM_USB_DFLT", "apple,tunable-lane1-usb", 0x12000, 0x1000, true},
    {"tunable_LN1_TX_TOP_USB_DFLT", "apple,tunable-lane1-usb", 0x13000, 0x1000, true},
    {"tunable_LN1_TX_SHM_USB_DFLT", "apple,tunable-lane1-usb", 0x14000, 0x1000, true},
};

/*
 * A T6030 ATC PHY wired as a fixed DisplayPort transmitter (the J514S HDMI
 * port's): the calibration its power-up applies, in this order, in one list.
 */
static const struct adt_tunable_info atc_tunables_t6030_dp[] = {
    {"tunable_AUSCMN_DIG", "apple,tunable-dp-calibration", 0x800, 0x200, true},
    {"tunable_AUSPLL_CORE", "apple,tunable-dp-calibration", 0x2200, 0x4000, true},
    {"tunable_AUX_TOP", "apple,tunable-dp-calibration", 0x16000, 0x4000, true},
    {"tunable_AUSCMN_SHM", "apple,tunable-dp-calibration", 0xa00, 0x200, true},
    {"tunable_CLKMON_CFG", "apple,tunable-dp-calibration", 0x2600, 0x100, true},
};

/*
 * T8152 (J873g): the ADT's groups by name, at the PHY window offsets they apply to, in the order
 * the Linux PHY applies each list. A port that runs only USB3 on lane 0 (apple,fixed-usb3: the
 * front hub's) takes the USBC0 groups and lane 0's USB list; every other port runs both CIO
 * (both lanes) and USB3 (either lane by plug orientation), lane 1 at lane 0 + 0x9000. On those
 * Type-C ports the USBC0 groups sit at the front of each lane's USB list so CIO mode never
 * writes them. The ADT has lane 0's groups only. One ACIOPHY_CMN_DFLT row differs between the
 * four PHYs of the same Mac, so it is calibration: it has to come from each Mac's own ADT.
 */
static const struct adt_tunable_info atc_tunables_t8152_cio[] = {
    {"tunable_ACIOPHY_CMN_DFLT", "apple,tunable-common-a", 0x800, 0x100, true},
    {"tunable_CIOPLL_CORE_DFLT", "apple,tunable-common-a", 0x1600, 0x100, true},
    {"tunable_ATC_FABRIC", "apple,tunable-common-b", 0x6c000, 0x200, true},
    {"tunable_DPPLL_CORE_DFLT", "apple,tunable-common-b", 0x1000, 0x200, true},
    {"tunable_DPPLL_TOP_DFLT", "apple,tunable-common-b", 0xe00, 0x100, true},
    {"tunable_CIOPLL_TOP_DFLT", "apple,tunable-common-b", 0x1400, 0x100, true},
    {"tunable_CIO_SHIM_CIO", "apple,tunable-common-b", 0x1a00, 0x100, true},
    {"tunable_LN0_ARBITER_REGS_DFLT", "apple,tunable-lane0-cio", 0x8280, 0x100, true},
    {"tunable_LN0_RX_TOP_REGS_DFLT", "apple,tunable-lane0-cio", 0x8cf0, 0x100, true},
    {"tunable_LN0_RX_DFE_REGS_DFLT", "apple,tunable-lane0-cio", 0x77c0, 0x100, true},
    {"tunable_LN0_SMGR_REGS_DFLT", "apple,tunable-lane0-cio", 0x7d80, 0x100, true},
    {"tunable_LN0_RXAEQ_TOP_REGS_DFLT", "apple,tunable-lane0-cio", 0x79c0, 0x400, true},
    {"tunable_LN0_RX_SHM_REGS_DFLT", "apple,tunable-lane0-cio", 0x8700, 0x100, true},
    {"tunable_LN0_TXSEQ_REGS_DFLT", "apple,tunable-lane0-cio", 0x4c80, 0x100, true},
    {"tunable_LN0_TX_SHM_AHB_DFLT", "apple,tunable-lane0-cio", 0x4f90, 0x100, true},
    {"tunable_LN0_ASDC_TXSPL_CM_DFLT", "apple,tunable-lane0-cio", 0x4e20, 0x100, true},
    {"tunable_LN0_ASDC_TXSPL_CM_DFLT", "apple,tunable-lane0-cio", 0x8980, 0x100, true},
    {"tunable_LN0_DIV40_REGS_DFLT", "apple,tunable-lane0-cio", 0x8580, 0x100, true},
    {"tunable_LN0_RX_PCTRL_REGS_DFLT", "apple,tunable-lane0-cio", 0x8600, 0x100, true},
    {"tunable_LN0_CTLE_EQ_REGS_DFLT", "apple,tunable-lane0-cio", 0x7f80, 0x100, true},
    {"tunable_L0_RXCALACC_HALFUI_DFLT", "apple,tunable-lane0-cio", 0x7300, 0x100, true},
    {"tunable_L0_RXCALACC_EDSKEW_DFLT", "apple,tunable-lane0-cio", 0x7280, 0x100, true},
    {"tunable_LN0_TXSPL_TXDCC_DFLT", "apple,tunable-lane0-cio", 0x4d80, 0x100, true},
    {"tunable_LN0_CTLE_EQ_REGS_CIO", "apple,tunable-lane0-cio", 0x7f80, 0x100, true},
    {"tunable_LN0_SMGR_REGS_CIO", "apple,tunable-lane0-cio", 0x7d80, 0x100, true},
    {"tunable_LN0_RXAEQ_TOP_REGS_CIO", "apple,tunable-lane0-cio", 0x79c0, 0x200, true},
    {"tunable_LN0_RXTX_TXD_CFG_CIO", "apple,tunable-lane0-cio", 0x8af0, 0x100, true},
    {"tunable_LN0_RXTX_TXD_CFG_CIO", "apple,tunable-lane0-cio", 0x4e90, 0x100, true},
    {"tunable_LN0_ARBITER_REGS_DFLT", "apple,tunable-lane1-cio", 0x11280, 0x100, true},
    {"tunable_LN0_RX_TOP_REGS_DFLT", "apple,tunable-lane1-cio", 0x11cf0, 0x100, true},
    {"tunable_LN0_RX_DFE_REGS_DFLT", "apple,tunable-lane1-cio", 0x107c0, 0x100, true},
    {"tunable_LN0_SMGR_REGS_DFLT", "apple,tunable-lane1-cio", 0x10d80, 0x100, true},
    {"tunable_LN0_RXAEQ_TOP_REGS_DFLT", "apple,tunable-lane1-cio", 0x109c0, 0x400, true},
    {"tunable_LN0_RX_SHM_REGS_DFLT", "apple,tunable-lane1-cio", 0x11700, 0x100, true},
    {"tunable_LN0_TXSEQ_REGS_DFLT", "apple,tunable-lane1-cio", 0xdc80, 0x100, true},
    {"tunable_LN0_TX_SHM_AHB_DFLT", "apple,tunable-lane1-cio", 0xdf90, 0x100, true},
    {"tunable_LN0_ASDC_TXSPL_CM_DFLT", "apple,tunable-lane1-cio", 0xde20, 0x100, true},
    {"tunable_LN0_ASDC_TXSPL_CM_DFLT", "apple,tunable-lane1-cio", 0x11980, 0x100, true},
    {"tunable_LN0_DIV40_REGS_DFLT", "apple,tunable-lane1-cio", 0x11580, 0x100, true},
    {"tunable_LN0_RX_PCTRL_REGS_DFLT", "apple,tunable-lane1-cio", 0x11600, 0x100, true},
    {"tunable_LN0_CTLE_EQ_REGS_DFLT", "apple,tunable-lane1-cio", 0x10f80, 0x100, true},
    {"tunable_L0_RXCALACC_HALFUI_DFLT", "apple,tunable-lane1-cio", 0x10300, 0x100, true},
    {"tunable_L0_RXCALACC_EDSKEW_DFLT", "apple,tunable-lane1-cio", 0x10280, 0x100, true},
    {"tunable_LN0_TXSPL_TXDCC_DFLT", "apple,tunable-lane1-cio", 0xdd80, 0x100, true},
    {"tunable_LN0_CTLE_EQ_REGS_CIO", "apple,tunable-lane1-cio", 0x10f80, 0x100, true},
    {"tunable_LN0_SMGR_REGS_CIO", "apple,tunable-lane1-cio", 0x10d80, 0x100, true},
    {"tunable_LN0_RXAEQ_TOP_REGS_CIO", "apple,tunable-lane1-cio", 0x109c0, 0x200, true},
    {"tunable_LN0_RXTX_TXD_CFG_CIO", "apple,tunable-lane1-cio", 0x11af0, 0x100, true},
    {"tunable_LN0_RXTX_TXD_CFG_CIO", "apple,tunable-lane1-cio", 0xde90, 0x100, true},
};
static const struct adt_tunable_info atc_tunables_t8152_usb3[] = {
    {"tunable_ACIOPHY_CMN_DFLT", "apple,tunable-common-a", 0x800, 0x100, true},
    {"tunable_CIOPLL_CORE_DFLT", "apple,tunable-common-a", 0x1600, 0x100, true},
    {"tunable_ATC_FABRIC", "apple,tunable-common-b", 0x6c000, 0x200, true},
    {"tunable_DPPLL_CORE_DFLT", "apple,tunable-common-b", 0x1000, 0x200, true},
    {"tunable_DPPLL_TOP_DFLT", "apple,tunable-common-b", 0xe00, 0x100, true},
    {"tunable_CIOPLL_TOP_DFLT", "apple,tunable-common-b", 0x1400, 0x100, true},
    {"tunable_ACIOPHY_USBC0_DFLT", "apple,tunable-common-b", 0x15c00, 0x100, true},
    {"tunable_ACIOPHY_USBC0_USB", "apple,tunable-common-b", 0x15c00, 0x100, true},
    {"tunable_LN0_ARBITER_REGS_DFLT", "apple,tunable-lane0-usb", 0x8280, 0x100, true},
    {"tunable_LN0_RX_TOP_REGS_DFLT", "apple,tunable-lane0-usb", 0x8cf0, 0x100, true},
    {"tunable_LN0_RX_DFE_REGS_DFLT", "apple,tunable-lane0-usb", 0x77c0, 0x100, true},
    {"tunable_LN0_SMGR_REGS_DFLT", "apple,tunable-lane0-usb", 0x7d80, 0x100, true},
    {"tunable_LN0_RXAEQ_TOP_REGS_DFLT", "apple,tunable-lane0-usb", 0x79c0, 0x400, true},
    {"tunable_LN0_RX_SHM_REGS_DFLT", "apple,tunable-lane0-usb", 0x8700, 0x100, true},
    {"tunable_LN0_TXSEQ_REGS_DFLT", "apple,tunable-lane0-usb", 0x4c80, 0x100, true},
    {"tunable_LN0_TX_SHM_AHB_DFLT", "apple,tunable-lane0-usb", 0x4f90, 0x100, true},
    {"tunable_LN0_ASDC_TXSPL_CM_DFLT", "apple,tunable-lane0-usb", 0x4e20, 0x100, true},
    {"tunable_LN0_ASDC_TXSPL_CM_DFLT", "apple,tunable-lane0-usb", 0x8980, 0x100, true},
    {"tunable_LN0_DIV40_REGS_DFLT", "apple,tunable-lane0-usb", 0x8580, 0x100, true},
    {"tunable_LN0_RX_PCTRL_REGS_DFLT", "apple,tunable-lane0-usb", 0x8600, 0x100, true},
    {"tunable_LN0_CTLE_EQ_REGS_DFLT", "apple,tunable-lane0-usb", 0x7f80, 0x100, true},
    {"tunable_L0_RXCALACC_HALFUI_DFLT", "apple,tunable-lane0-usb", 0x7300, 0x100, true},
    {"tunable_L0_RXCALACC_EDSKEW_DFLT", "apple,tunable-lane0-usb", 0x7280, 0x100, true},
    {"tunable_LN0_TXSPL_TXDCC_DFLT", "apple,tunable-lane0-usb", 0x4d80, 0x100, true},
    {"tunable_LN0_SMGR_REGS_USB", "apple,tunable-lane0-usb", 0x7d80, 0x100, true},
    {"tunable_LN0_DETECTOR_REGS_USB", "apple,tunable-lane0-usb", 0x8480, 0x100, true},
    {"tunable_LN0_DIV40_REGS_USB", "apple,tunable-lane0-usb", 0x8580, 0x100, true},
    {"tunable_LN0_CTLE_EQ_REGS_USB", "apple,tunable-lane0-usb", 0x7f80, 0x100, true},
    {"tunable_LN0_RXAEQ_TOP_REGS_USB", "apple,tunable-lane0-usb", 0x79c0, 0x200, true},
    {"tunable_LN0_TXSEQ_REGS_USB", "apple,tunable-lane0-usb", 0x4c80, 0x100, true},
};

static const struct atc_fuse_info atc_fuses_t8103_port0[] = {
    {0x23d2bc434, 9, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x23d2bc434, 15, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x23d2bc434, 21, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x23d2bc434, 23, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x23d2bc434, 4, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x23d2bc430, 29, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x23d2bc430, 26, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x23d2bc434, 2, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x23d2bc430, 31, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x23d2bc434, 4, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t8103_port1[] = {
    {0x23d2bc438, 19, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x23d2bc438, 25, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x23d2bc438, 31, 1, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    /* next three rows are some kind of workaround for port 1 */
    {0x23d2bc438, 14, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x23d2bc43c, 0, 1, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x23d2bc43c, 1, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x23d2bc438, 7, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x23d2bc438, 4, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x23d2bc438, 12, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x23d2bc438, 9, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x23d2bc438, 14, 4, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t6000_port0[] = {
    {0x2922bca14, 5, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x2922bca14, 11, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x2922bca14, 17, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x2922bca14, 19, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x2922bca14, 0, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x2922bca10, 25, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x2922bca10, 22, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x2922bca10, 30, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x2922bca10, 27, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x2922bca14, 0, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t6000_port1[] = {
    {0x2922bca18, 15, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x2922bca18, 21, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x2922bca18, 27, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x2922bca18, 29, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x2922bca18, 10, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x2922bca18, 3, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x2922bca18, 0, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x2922bca18, 8, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x2922bca18, 5, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x2922bca18, 10, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t6000_port2[] = {
    {0x2922bca1c, 25, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x2922bca1c, 31, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x2922bca20, 5, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x2922bca20, 7, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x2922bca1c, 20, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x2922bca1c, 13, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x2922bca1c, 10, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x2922bca1c, 18, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x2922bca1c, 15, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x2922bca1c, 20, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t6000_port3[] = {
    {0x2922bca24, 3, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x2922bca24, 9, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x2922bca24, 15, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x2922bca24, 17, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x2922bca20, 30, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x2922bca20, 23, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x2922bca20, 20, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x2922bca20, 28, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x2922bca20, 25, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x2922bca20, 30, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t6000_port4[] = {
    {0x22922bca14, 5, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x22922bca14, 11, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x22922bca14, 17, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x22922bca14, 19, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x22922bca14, 0, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x22922bca10, 25, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x22922bca10, 22, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x22922bca10, 30, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x22922bca10, 27, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x22922bca14, 0, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t6000_port5[] = {
    {0x22922bca18, 15, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x22922bca18, 21, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x22922bca18, 27, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x22922bca18, 29, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x22922bca18, 10, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x22922bca18, 3, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x22922bca18, 0, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x22922bca18, 8, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x22922bca18, 5, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x22922bca18, 10, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t8112_port0[] = {
    {0x23d2c8484, 3, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x23d2c8484, 9, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x23d2c8484, 15, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x23d2c8484, 17, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x23d2c8480, 30, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x23d2c8480, 23, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x23d2c8480, 20, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x23d2c8480, 28, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x23d2c8480, 25, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x23d2c8480, 30, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

static const struct atc_fuse_info atc_fuses_t8112_port1[] = {
    {0x23d2c8488, 13, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0},
    {0x23d2c8488, 19, 6, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE1},
    {0x23d2c8488, 25, 2, CIO3PLL_FRACN_CAN, CIO3PLL_DLL_CAL_START_CAPCODE},
    {0x23d2c8488, 27, 3, CIO3PLL_DTC_VREG, CIO3PLL_DTC_VREG_ADJUST},
    {0x23d2c8488, 8, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
    {0x23d2c8488, 1, 2, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_ENCAP_EFUSE},
    {0x23d2c8484, 30, 3, AUSPLL_DCO_EFUSE_SPARE, AUSPLL_RODCO_BIAS_ADJUST_EFUSE},
    {0x23d2c8488, 6, 2, AUSPLL_FRACN_CAN, AUSPLL_DLL_START_CAPCODE},
    {0x23d2c8488, 3, 3, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_ADJUST},
    {0x23d2c8488, 8, 5, AUS_COMMON_SHIM_BLK_VREG, AUS_VREG_TRIM},
};

// Order "atc-phy" compatibles in reverse chronologically order to deal with mutliple compatible
// strings in ADT atc-phy nodes.
static const struct atc_fuse_hw atc_fuses[] = {
    {"atc-phy,t8152", -1, NULL, 0},
    {"atc-phy,t8142", -1, NULL, 0},
    {"atc-phy,t8132", -1, NULL, 0},
    {"atc-phy,t8130", -1, NULL, 0},
    {"atc-phy,t8122", -1, NULL, 0},
    {"atc-phy,t6020", -1, NULL, 0},
    {"atc-phy,t8112", 0, atc_fuses_t8112_port0, ARRAY_SIZE(atc_fuses_t8112_port0)},
    {"atc-phy,t8112", 1, atc_fuses_t8112_port1, ARRAY_SIZE(atc_fuses_t8112_port1)},
    /* t6002 uses the same fuses and the same atc-phy,t6000 compatible */
    {"atc-phy,t6000", 0, atc_fuses_t6000_port0, ARRAY_SIZE(atc_fuses_t6000_port0)},
    {"atc-phy,t6000", 1, atc_fuses_t6000_port1, ARRAY_SIZE(atc_fuses_t6000_port1)},
    {"atc-phy,t6000", 2, atc_fuses_t6000_port2, ARRAY_SIZE(atc_fuses_t6000_port2)},
    {"atc-phy,t6000", 3, atc_fuses_t6000_port3, ARRAY_SIZE(atc_fuses_t6000_port3)},
    {"atc-phy,t6000", 4, atc_fuses_t6000_port4, ARRAY_SIZE(atc_fuses_t6000_port4)},
    {"atc-phy,t6000", 5, atc_fuses_t6000_port5, ARRAY_SIZE(atc_fuses_t6000_port5)},
    {"atc-phy,t8103", 0, atc_fuses_t8103_port0, ARRAY_SIZE(atc_fuses_t8103_port0)},
    {"atc-phy,t8103", 1, atc_fuses_t8103_port1, ARRAY_SIZE(atc_fuses_t8103_port1)},
};

static u32 read_fuse(const struct atc_fuse_info *fuse)
{
    union {
        u64 dword;
        u32 words[2];
    } fuse_data;

    if (fuse->fuse_bit + fuse->fuse_len > 64) {
        printf("kboot: ATC fuse 0x%lx:%d:%d out of range\n", fuse->fuse_addr, fuse->fuse_bit,
               fuse->fuse_len);
        return 0;
    }

    /* Any other read triggers SErrors */
    fuse_data.words[0] = read32(fuse->fuse_addr);
    fuse_data.words[1] = read32(fuse->fuse_addr + 4);

    /*
     * Assuming we read 01 23 45 67 89 ab cd ef above and have bit_offset 12
     * and len 4 we want to end up with 0x2. When treating the data as u64
     * this is 0xefcdab8967452301 such that we can simply shift it by 12 bits
     * to get 0x000efcdab8967452 and then AND it with 0xf to
     * finally get 0x2 which is the value we want.
     */
    fuse_data.dword >>= fuse->fuse_bit;
    fuse_data.dword &= (1ULL << fuse->fuse_len) - 1;
    return FIELD_PREP(fuse->reg_mask, fuse_data.dword);
}

void kboot_atc_apply_t8103_fuses(int port, u64 core_base)
{
    const struct atc_fuse_info *fuses = NULL;
    size_t n_fuses = 0;

    if (port == 0) {
        fuses = atc_fuses_t8103_port0;
        n_fuses = ARRAY_SIZE(atc_fuses_t8103_port0);
    } else if (port == 1) {
        fuses = atc_fuses_t8103_port1;
        n_fuses = ARRAY_SIZE(atc_fuses_t8103_port1);
    }
    for (size_t i = 0; i < n_fuses; ++i) {
        u64 addr = core_base + fuses[i].reg_offset;
        write32(addr, (read32(addr) & ~fuses[i].reg_mask) | read_fuse(&fuses[i]));
    }
}

static int dt_append_atc_fuses_helper(void *dt, int fdt_node, const struct atc_fuse_info *fuses,
                                      size_t n_fuses)
{
    for (size_t i = 0; i < n_fuses; ++i) {
        if (fdt_appendprop_u32(dt, fdt_node, "apple,tunable-common-a", fuses[i].reg_offset) < 0)
            return -1;
        if (fdt_appendprop_u32(dt, fdt_node, "apple,tunable-common-a", fuses[i].reg_mask) < 0)
            return -1;
        if (fdt_appendprop_u32(dt, fdt_node, "apple,tunable-common-a", read_fuse(&fuses[i])) < 0)
            return -1;
    }

    return 0;
}

static int dt_append_fuses(void *dt, int adt_node, int fdt_node, int port)
{
    for (size_t i = 0; i < ARRAY_SIZE(atc_fuses); ++i) {
        if (!adt_is_compatible_at(adt, adt_node, atc_fuses[i].compatible, 0))
            continue;
        if (atc_fuses[i].port >= 0 && port != atc_fuses[i].port)
            continue;

        /*
         * Starting with t6020 fuses are no longer required. Create an empty
         * property to indicate to the driver that no fuses are intentional.
         */
        if (!atc_fuses[i].fuses)
            return fdt_setprop(dt, fdt_node, "apple,tunable-common-a", NULL, 0);

        return dt_append_atc_fuses_helper(dt, fdt_node, atc_fuses[i].fuses, atc_fuses[i].n_fuses);
    }

    /*
     * don't fail here until we have added all devices to retain backwards
     * compatibility with the previous atcphy version
     */
    printf("kboot: no fuses found for atcphy port %d\n", port);
    return 0;
}

static int dt_append_atc_tunable(void *dt, int adt_node, int fdt_node,
                                 const struct adt_tunable_info *tunable_info)
{
    u32 tunables_len;
    const struct atc_tunable *tunable_adt =
        adt_getprop(adt, adt_node, tunable_info->adt_name, &tunables_len);

    // Alias tunable_ATC0AXI2AF to tunable_ATCAXI2AF, seen on M4 Mac mini (J773g)
    if (!tunable_adt && !strcmp(tunable_info->adt_name, "tunable_ATC0AXI2AF")) {
        tunable_adt = adt_getprop(adt, adt_node, "tunable_ATCAXI2AF", &tunables_len);
    }

    if (!tunable_adt) {
        printf("ADT: tunable %s not found\n", tunable_info->adt_name);

        if (tunable_info->required)
            return -1;
        else
            return 0;
    }

    if (tunables_len % sizeof(*tunable_adt)) {
        printf("ADT: tunable %s with invalid length %d\n", tunable_info->adt_name, tunables_len);
        return -1;
    }

    u32 n_tunables = tunables_len / sizeof(*tunable_adt);
    for (size_t j = 0; j < n_tunables; j++) {
        const struct atc_tunable *tunable = &tunable_adt[j];

        if (tunable->size != 32) {
            printf("kboot: ATC tunable has invalid size %d\n", tunable->size);
            return -1;
        }

        if (tunable->offset % (tunable->size / 8)) {
            printf("kboot: ATC tunable has unaligned offset %x\n", tunable->offset);
            return -1;
        }

        if (tunable->offset + (tunable->size / 8) > tunable_info->reg_size) {
            printf("kboot: ATC tunable has invalid offset %x\n", tunable->offset);
            return -1;
        }

        if (fdt_appendprop_u32(dt, fdt_node, tunable_info->fdt_name,
                               tunable->offset + tunable_info->reg_offset) < 0)
            return -1;
        if (fdt_appendprop_u32(dt, fdt_node, tunable_info->fdt_name, tunable->mask) < 0)
            return -1;
        if (fdt_appendprop_u32(dt, fdt_node, tunable_info->fdt_name, tunable->value) < 0)
            return -1;
    }

    return 0;
}

/*
 * T6030 atc-phy3 drives only the HDMI port, as a DisplayPort PHY. Its USB and CIO lane tunables
 * are optional: if the ADT does not have them, the common tunables (which DisplayPort needs) are
 * still passed, and the kernel keeps the PHY to DisplayPort. Every other PHY needs every required
 * entry, as before.
 */
static bool atc_lanes_optional(int port)
{
    return chip_id == T6030 && port == 3;
}

static bool atc_lane_tunable(const struct adt_tunable_info *t)
{
    static const char prefix[] = "apple,tunable-lane";
    return !strncmp(t->fdt_name, prefix, sizeof(prefix) - 1);
}

/* The absent optional entries, for one log line: a ';'-separated list, cut short with "..." */
struct atc_absent {
    char list[192];
    int count;
    bool cut;
};

static void atc_note_absent(struct atc_absent *a, const char *name)
{
    size_t used = strlen(a->list);
    size_t sep = used ? 1 : 0;

    a->count++;
    if (a->cut)
        return;
    /* Keep room for ";..." */
    if (used + sep + strlen(name) + 4 >= sizeof(a->list)) {
        strcpy(a->list + used, sep ? ";..." : "...");
        a->cut = true;
        return;
    }
    if (sep)
        a->list[used++] = ';';
    strcpy(a->list + used, name);
}

/* J700's DP lists use the same native ATC records as the USB lists above, but
 * their grouping and destination windows are distinct. Keep this map in the
 * order in which the Linux ATC PHY consumes the lists. */
struct j700_atc_group {
    const char *adt_name;
    u8 reg_index;
    u8 output;
    u64 bank_base;
    u64 bank_size;
    u32 rebase;
};

enum { J700_AXI2AF, J700_DP_PRE, J700_DP_LPDPTX, J700_DP_POST, J700_LISTS };

static const char *const j700_list_names[J700_LISTS] = {
    "apple,tunable-axi2af",
    "apple,tunable-dp-common-pre",
    "apple,tunable-dp-lpdptx",
    "apple,tunable-dp-common-post",
};

static const struct j700_atc_group j700_atc_groups[] = {
    {"tunable_ATC0AXI2AF", 31, J700_AXI2AF, 0x408000000, 0x1000000, 0},
    {"tunable_ATC_FABRIC", 3, J700_DP_PRE, 0x40b044000, 0x4000, 0x44000},
    {"tunable_ATC_COMMON_CFG", 32, J700_DP_LPDPTX, 0x40b050000, 0x4000, 0},
    {"tunable_AUSCMN_DIG", 5, J700_DP_POST, 0x40b000800, 0x4000, 0x800},
    {"tunable_AUSPLL_CORE", 9, J700_DP_POST, 0x40b002200, 0x4000, 0x2200},
    {"tunable_AUX_TOP", 26, J700_DP_POST, 0x40b016000, 0x4000, 0x16000},
};

static const char *const j700_training_names[] = {
    "dp-training-table",      "dp-training-table-rbr",  "dp-training-table-hbr",
    "dp-training-table-hbr2", "dp-training-table-hbr3",
};

struct j700_atc_output {
    u8 *data;
    int len;
    bool present;
};

static u32 j700_le32(const u8 *p)
{
    return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static u64 j700_le64(const u8 *p)
{
    return (u64)j700_le32(p) | (u64)j700_le32(p + 4) << 32;
}

static void j700_be32(u8 *p, u32 value)
{
    p[0] = value >> 24;
    p[1] = value >> 16;
    p[2] = value >> 8;
    p[3] = value;
}

static int j700_atc_resource(void *dt, int node, const char *name, u64 base, u64 size)
{
    int index = fdt_stringlist_search(dt, node, "reg-names", name);
    int len;
    const u8 *reg = fdt_getprop(dt, node, "reg", &len);

    if (index < 0 || !reg || len < 0 || len % 16 || (size_t)index >= (size_t)len / 16)
        return -1;
    const u8 *entry = reg + 16 * index;
    if (fdt64_ld((const fdt64_t *)entry) != base || fdt64_ld((const fdt64_t *)(entry + 8)) != size)
        return -1;
    return 0;
}

static void j700_atc_clear_dp(void *dt, int node)
{
    for (size_t i = J700_DP_PRE; i < J700_LISTS; i++)
        fdt_delprop(dt, node, j700_list_names[i]);
    for (size_t i = 0; i < ARRAY_SIZE(j700_training_names); i++) {
        char name[48];
        snprintf(name, sizeof(name), "apple,%s", j700_training_names[i]);
        fdt_delprop(dt, node, name);
    }
}

static int j700_atc_check_bank(int *adt_path, int adt_node, const struct j700_atc_group *group)
{
    u32 reg_len, ranges_len;
    const u8 *reg = adt_getprop(adt, adt_node, "reg", &reg_len);
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0 || !reg || reg_len % 16 || (size_t)group->reg_index >= reg_len / 16)
        return -1;
    const u8 *ranges = adt_getprop(adt, arm_io, "ranges", &ranges_len);
    if (!ranges || ranges_len != 7 * 24)
        return -1;

    const u8 *entry = reg + group->reg_index * 16;
    u64 child_addr = j700_le64(entry);
    u64 size = j700_le64(entry + 8);
    if (size != group->bank_size)
        return -1;

    int matches = 0;
    for (u32 pos = 0; pos < ranges_len; pos += 24) {
        u64 start = j700_le64(ranges + pos);
        u64 parent = j700_le64(ranges + pos + 8);
        u64 length = j700_le64(ranges + pos + 16);
        if (child_addr < start || size > length || child_addr - start > length - size)
            continue;
        if (parent > UINT64_MAX - (child_addr - start) ||
            parent + (child_addr - start) != group->bank_base)
            return -1;
        matches++;
    }
    if (matches != 1)
        return -1;

    u64 translated, translated_size;
    if (adt_get_reg(adt, adt_path, "reg", group->reg_index, &translated, &translated_size) < 0 ||
        translated != group->bank_base || translated_size != group->bank_size)
        return -1;
    return 0;
}

static int j700_atc_prepare_group(int *adt_path, int adt_node, const struct j700_atc_group *group,
                                  struct j700_atc_output *out, u32 resource_size)
{
    u32 len;
    const u8 *raw = adt_getprop(adt, adt_node, group->adt_name, &len);
    if (!raw || len % 12 || j700_atc_check_bank(adt_path, adt_node, group) ||
        len > (u32)(INT32_MAX - out->len))
        return -1;

    for (u32 pos = 0; pos < len; pos += 12) {
        u32 packed = j700_le32(raw + pos);
        u32 local = packed & 0xffffff;
        u64 dest = (u64)group->rebase + local;
        if (packed >> 24 != 32 || local % 4 || (u64)local + 4 > group->bank_size ||
            dest + 4 > resource_size)
            return -1;
    }

    int old_len = out->len;
    int new_len = old_len + len;
    u8 *data = malloc(new_len ? new_len : 1);
    if (!data)
        return -1;
    if (old_len)
        memcpy(data, out->data, old_len);
    free(out->data);
    out->data = data;
    out->len = new_len;
    out->present = true;

    for (u32 pos = 0; pos < len; pos += 12) {
        u32 packed = j700_le32(raw + pos);
        j700_be32(data + old_len + pos, group->rebase + (packed & 0xffffff));
        j700_be32(data + old_len + pos + 4, j700_le32(raw + pos + 4));
        j700_be32(data + old_len + pos + 8, j700_le32(raw + pos + 8));
    }
    return 0;
}

static void dt_export_j700_atc(void *dt, int adt_node, int fdt_node)
{
    if (chip_id != T8140 || fdt_node_check_compatible(dt, 0, "apple,j700") ||
        fdt_node_check_compatible(dt, fdt_node, "apple,t8140-atcphy"))
        return;

    fdt_delprop(dt, fdt_node, j700_list_names[J700_AXI2AF]);
    j700_atc_clear_dp(dt, fdt_node);
    if (adt_node < 0 || !adt_is_compatible_at(adt, adt_node, "atc-phy,t8130", 0))
        return;

    int adt_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/atc-phy0", adt_path) != adt_node)
        return;

    struct j700_atc_output output[J700_LISTS + ARRAY_SIZE(j700_training_names)] = {0};
    bool dp_valid = true;
    if (j700_atc_resource(dt, fdt_node, "axi2af", 0x408000000, 0x8000) ||
        j700_atc_prepare_group(adt_path, adt_node, &j700_atc_groups[0], &output[J700_AXI2AF],
                               0x8000)) {
        fdt_delprop(dt, fdt_node, j700_list_names[J700_AXI2AF]);
    } else if (fdt_setprop(dt, fdt_node, j700_list_names[J700_AXI2AF], output[J700_AXI2AF].data,
                           output[J700_AXI2AF].len)) {
        fdt_delprop(dt, fdt_node, j700_list_names[J700_AXI2AF]);
    }

    if (j700_atc_resource(dt, fdt_node, "core", 0x40b000000, 0x4c000) ||
        j700_atc_resource(dt, fdt_node, "lpdptx", 0x40b050000, 0x4000))
        dp_valid = false;
    for (size_t i = 1; dp_valid && i < ARRAY_SIZE(j700_atc_groups); i++) {
        const struct j700_atc_group *group = &j700_atc_groups[i];
        u32 size = group->output == J700_DP_LPDPTX ? 0x4000 : 0x4c000;
        if (j700_atc_prepare_group(adt_path, adt_node, group, &output[group->output], size))
            dp_valid = false;
    }
    for (size_t i = 0; dp_valid && i < ARRAY_SIZE(j700_training_names); i++) {
        u32 len;
        const u8 *raw = adt_getprop(adt, adt_node, j700_training_names[i], &len);
        if (!raw) {
            if (i == 0)
                dp_valid = false;
            continue;
        }
        if (len != 64) {
            dp_valid = false;
            break;
        }
        output[J700_LISTS + i].data = malloc(64);
        if (!output[J700_LISTS + i].data) {
            dp_valid = false;
            break;
        }
        output[J700_LISTS + i].len = 64;
        output[J700_LISTS + i].present = true;
        for (size_t cell = 0; cell < 16; cell++)
            j700_be32(output[J700_LISTS + i].data + cell * 4, j700_le32(raw + cell * 4));
    }

    /* Remove template values even when the current ADT bundle is absent. */
    j700_atc_clear_dp(dt, fdt_node);
    if (dp_valid) {
        for (size_t i = J700_DP_PRE; i < J700_LISTS; i++) {
            if (fdt_setprop(dt, fdt_node, j700_list_names[i], output[i].data, output[i].len))
                dp_valid = false;
        }
        for (size_t i = 0; dp_valid && i < ARRAY_SIZE(j700_training_names); i++) {
            if (!output[J700_LISTS + i].present)
                continue;
            char name[48];
            snprintf(name, sizeof(name), "apple,%s", j700_training_names[i]);
            if (fdt_setprop(dt, fdt_node, name, output[J700_LISTS + i].data,
                            output[J700_LISTS + i].len))
                dp_valid = false;
        }
        if (!dp_valid)
            j700_atc_clear_dp(dt, fdt_node);
    }
    if (!dp_valid)
        printf("kboot: J700 ATC DisplayPort tables unavailable\n");
    for (size_t i = 0; i < ARRAY_SIZE(output); i++)
        free(output[i].data);
}

/* Only the DP calibration: this PHY has no USB, USB4 or Type-C side. */
static void dt_copy_atc_t6030_dp_tunables(void *dt, int adt_node, int fdt_node,
                                          const char *adt_path)
{
    const char *name = atc_tunables_t6030_dp[0].fdt_name;

    fdt_delprop(dt, fdt_node, name);
    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t6030_dp); ++i) {
        if (dt_append_atc_tunable(dt, adt_node, fdt_node, &atc_tunables_t6030_dp[i])) {
            fdt_delprop(dt, fdt_node, name);
            printf("FDT: Unable to copy the DP calibration for %s\n", adt_path);
            return;
        }
    }
    printf("FDT: Copied the DP calibration for %s\n", adt_path);
}

/*
 * T8152 Type-C ports run both CIO and USB3 (either lane by plug orientation). Publish both USB3
 * lane lists together from the shared T8152 USB3 group table so missing or malformed USB3
 * calibration clears only the two USB3 properties and leaves valid common/CIO tuning intact.
 */
static void dt_copy_t8152_cio_usb3_tunables(void *dt, int adt_node, int fdt_node,
                                            const char *adt_path)
{
    static const char lane_names[][24] = {
        "apple,tunable-lane0-usb",
        "apple,tunable-lane1-usb",
    };

    for (size_t lane = 0; lane < ARRAY_SIZE(lane_names); lane++)
        fdt_delprop(dt, fdt_node, lane_names[lane]);

    for (size_t lane = 0; lane < ARRAY_SIZE(lane_names); lane++) {
        u32 lane_bias = lane ? 0x9000 : 0;

        for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8152_usb3); i++) {
            struct adt_tunable_info entry = atc_tunables_t8152_usb3[i];
            bool is_usbc0 = entry.reg_offset == 0x15c00;
            bool is_lane0 = !strcmp(entry.fdt_name, "apple,tunable-lane0-usb");

            if (!is_usbc0 && !is_lane0)
                continue;
            strncpy(entry.fdt_name, lane_names[lane], sizeof(entry.fdt_name) - 1);
            entry.fdt_name[sizeof(entry.fdt_name) - 1] = '\0';
            if (is_lane0)
                entry.reg_offset += lane_bias;
            u32 len;
            const void *raw = adt_getprop(adt, adt_node, entry.adt_name, &len);
            if (entry.required && (!raw || !len))
                goto cleanup;
            if (dt_append_atc_tunable(dt, adt_node, fdt_node, &entry))
                goto cleanup;
        }
    }
    return;

cleanup:
    for (size_t lane = 0; lane < ARRAY_SIZE(lane_names); lane++)
        fdt_delprop(dt, fdt_node, lane_names[lane]);
    printf("FDT: %s: T8152 USB3 lane tunables unavailable; keeping CIO tuning\n", adt_path);
}

/*
 * T6040-type Type-C PHY lists, by data: any device tree PHY node compatible with
 * apple,t6040-atcphy (T6040, T6041, and the T6032 PHY, which is atc-phy,t6032 in the ADT) that
 * its atcphyN alias leads to. Each list goes on the register window Linux's phy-apple-t6040
 * applies it through, at its offset there. A list is exported when the ADT has it and the node's
 * reg-names has its window; a list whose window the node does not describe is skipped (the
 * T6032 PHY has no axi2af-lioa or common-cfg window, and macOS reads no such list there). A list
 * whose window is described is required: without it the PHY gets none of them.
 *
 * The last two lists are optional: the pipehandler list (from the controller, usb-drdN, as on the
 * J614s) and the USB2 host list. A missing or unusable one is logged and left out; the others
 * still go. Without the pipehandler list Linux keeps the port at USB2.
 */
struct t6040_phy_list {
    const char *adt_name, *fdt_name, *window;
    u32 bias;
    bool controller, optional;
};

static const struct t6040_phy_list t6040_phy_lists[] = {
    {"tunable_ATC0AXI2AF", "apple,tunable-axi2af", "axi2af", 0},
    {"tunable_ATC_FABRIC", "apple,tunable-fabric", "fabric", 0},
    {"tunable_ATC_COMMON_CFG", "apple,tunable-common-cfg", "common-cfg", 0},
    {"tunable_ATC0AXI2AF_LIOA", "apple,tunable-axi2af-lioa", "axi2af-lioa", 0},
    {"tunable_LN0_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane0", "core", 0xd000},
    {"tunable_LN1_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane1", "core", 0x1d000},
    {"tunable_AUS40CMN_SHM", "apple,tunable-aus40cmn-shm", "core", 0xa00},
    {"tunable_AUSPLL_CORE", "apple,tunable-auspll", "core", 0x3200},
    {"tunable_CIO4PLL_CORE", "apple,tunable-cio4pll", "core", 0x3a00},
    {"tunable_UC_REGS_CIO_DFLT", "apple,tunable-cio-uc-regs", "core", 0x400},
    {"tunable_LN0_RX_TOP_CIO_DFLT", "apple,tunable-cio-lane0", "core", 0x9000},
    {"tunable_LN1_RX_TOP_CIO_DFLT", "apple,tunable-cio-lane1", "core", 0x19000},
    {"tunable_LN0_RX_EQ_CIO_DFLT", "apple,tunable-cio-lane0-eq", "core", 0xb000},
    {"tunable_LN1_RX_EQ_CIO_DFLT", "apple,tunable-cio-lane1-eq", "core", 0x1b000},
    {"tunable_PIPE_HANDLER_DEFAULT", "apple,tunable-pipehandler", "pipehandler", 0, true, true},
    {"tunable_USB2PHY_HOST", "apple,tunable-usb2-host", "bank0", 0, false, true},
};

/* 1 and the window's size if reg-names describes @name, 0 if not, -1 if its reg is unusable */
static int t6040_phy_window(void *dt, int node, const char *name, u64 *size)
{
    int index = fdt_stringlist_search(dt, node, "reg-names", name);
    if (index == -FDT_ERR_NOTFOUND)
        return 0;

    int parent = fdt_parent_offset(dt, node), alen, slen, len;
    const fdt32_t *acells = parent < 0 ? NULL : fdt_getprop(dt, parent, "#address-cells", &alen);
    const fdt32_t *scells = parent < 0 ? NULL : fdt_getprop(dt, parent, "#size-cells", &slen);
    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
    if (index < 0 || !acells || alen != 4 || fdt32_ld(acells) != 2 || !scells || slen != 4 ||
        fdt32_ld(scells) != 2 || !reg || len < 0 || len % 16 || index >= len / 16)
        return -1;
    *size = fdt64_ld(reg + 2 * index + 1);
    return 1;
}

static void dt_copy_t6040_phy_tunables(void *dt, int adt_node, int fdt_node, const char *adt_path,
                                       int port)
{
    char drd_path[32];
    int exported = 0;

    snprintf(drd_path, sizeof(drd_path), "/arm-io/usb-drd%d", port);
    int drd_node = adt_path_offset(adt, drd_path);

    for (size_t i = 0; i < ARRAY_SIZE(t6040_phy_lists); i++) {
        int ret = fdt_delprop(dt, fdt_node, t6040_phy_lists[i].fdt_name);
        if (ret && ret != -FDT_ERR_NOTFOUND)
            goto cleanup;
    }
    if (!fdt_getprop(dt, fdt_node, "reg-names", NULL)) {
        printf("FDT: %s: T6040-type PHY node has no reg-names\n", adt_path);
        goto cleanup;
    }

    for (size_t i = 0; i < ARRAY_SIZE(t6040_phy_lists); i++) {
        const struct t6040_phy_list *list = &t6040_phy_lists[i];
        int src = list->controller ? drd_node : adt_node;
        u64 size = 0;
        u32 len = 0;
        int described = t6040_phy_window(dt, fdt_node, list->window, &size);
        const void *data = src < 0 ? NULL : adt_getprop(adt, src, list->adt_name, &len);

        if (!described) {
            if (data)
                printf("FDT: %s: no %s window, %s skipped\n", adt_path, list->window,
                       list->adt_name);
            continue;
        }
        if (described < 0 || size <= list->bias) {
            printf("FDT: %s: unusable %s window for %s\n", adt_path, list->window, list->adt_name);
            if (list->optional)
                continue;
            goto cleanup;
        }
        if (!data || !len) {
            if (list->optional) {
                printf("FDT: %s: no %s in %s, %s left out\n", adt_path, list->adt_name,
                       list->controller ? drd_path : adt_path, list->fdt_name);
                continue;
            }
            printf("ADT: tunable %s not found\n", list->adt_name);
            goto cleanup;
        }

        u64 span = size - list->bias;
        struct adt_tunable_info info = {
            .reg_offset = list->bias,
            .reg_size = span > 0xffffffffu ? 0xffffffffu : (u32)span,
            .required = true,
        };
        strncpy(info.adt_name, list->adt_name, sizeof(info.adt_name) - 1);
        strncpy(info.fdt_name, list->fdt_name, sizeof(info.fdt_name) - 1);
        if (dt_append_atc_tunable(dt, src, fdt_node, &info)) {
            if (!list->optional)
                goto cleanup;
            fdt_delprop(dt, fdt_node, list->fdt_name);
            printf("FDT: %s: invalid %s, %s left out\n", adt_path, list->adt_name, list->fdt_name);
            continue;
        }
        exported++;
    }
    printf("FDT: %s: %d T6040-type PHY tunable lists copied\n", adt_path, exported);
    return;

cleanup:
    for (size_t i = 0; i < ARRAY_SIZE(t6040_phy_lists); i++)
        fdt_delprop(dt, fdt_node, t6040_phy_lists[i].fdt_name);
    printf("FDT: Unable to setup ATC tunables for %s - USB3/Thunderbolt will not work\n", adt_path);
}

/*
 * The controller tunables macOS applies in either role (usb-drdN in the ADT), for the dwc3 node
 * driven by that ATC PHY. dwc3-apple applies them after each core reset. Without them a controller
 * in device mode enumerates but never finishes SET_CONFIGURATION for a function that queues an
 * interrupt IN transfer during it (CDC NCM/ACM; seen on T8132 J713 and T8122 J615 on 27.2). The
 * ADT offsets are relative to the block each list names (dwc3 globals, debug, link registers),
 * which is what the windows below and dwc3-apple's blocks are.
 */
static const struct adt_tunable_info drd_default_tunables[] = {
    {"tunable_DRD_USB31_GBL_DEFAULT", "apple,tunable-gbl-default", 0, 0x600, true},
    {"tunable_DRD_USB31_DBG_DEFAULT", "apple,tunable-dbg", 0, 0x800, true},
    {"tunable_LINK_REGS_DEFAULT", "apple,tunable-link", 0, 0x800, true},
};

/* The dwc3 node whose first PHY is this ATC PHY node. */
static int dt_find_atc_controller(void *dt, int phy_node)
{
    u32 phandle = fdt_get_phandle(dt, phy_node);
    if (!phandle)
        return -1;

    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        int len;
        const fdt32_t *phys = fdt_getprop(dt, node, "phys", &len);

        if (phys && len >= (int)sizeof(*phys) && fdt32_ld(phys) == phandle &&
            fdt_stringlist_search(dt, node, "reg-names", "dwc3-core") >= 0)
            return node;
    }
    return -1;
}

/*
 * All of the controller defaults or none of them, for any ATC port whose usb-drdN carries them.
 * A controller whose ADT has none of the lists (M1, for one) is left as its device tree describes
 * it. The PHY is looked up by its alias here: a path read earlier points into /aliases, which
 * moves when properties are added to nodes before it.
 */
static void dt_copy_drd_default_tunables(void *dt, int port, const char *phy_alias)
{
    char adt_path[32];
    snprintf(adt_path, sizeof(adt_path), "/arm-io/usb-drd%d", port);
    int adt_node = adt_path_offset(adt, adt_path);
    bool listed = false;

    for (size_t i = 0; adt_node >= 0 && i < ARRAY_SIZE(drd_default_tunables); i++)
        listed |= adt_getprop(adt, adt_node, drd_default_tunables[i].adt_name, NULL) != NULL;
    if (!listed)
        return;

    const char *phy_path = fdt_get_alias(dt, phy_alias);
    int phy_node = phy_path ? fdt_path_offset(dt, phy_path) : -1;
    int node = phy_node < 0 ? -1 : dt_find_atc_controller(dt, phy_node);

    if (node < 0) {
        printf("FDT: no controller for %s: its defaults stay unset\n", adt_path);
        return;
    }
    for (size_t i = 0; i < ARRAY_SIZE(drd_default_tunables); i++)
        fdt_delprop(dt, node, drd_default_tunables[i].fdt_name);
    for (size_t i = 0; i < ARRAY_SIZE(drd_default_tunables); i++) {
        if (dt_append_atc_tunable(dt, adt_node, node, &drd_default_tunables[i])) {
            for (size_t j = 0; j < ARRAY_SIZE(drd_default_tunables); j++)
                fdt_delprop(dt, node, drd_default_tunables[j].fdt_name);
            printf("FDT: %s controller defaults incomplete; none passed\n", adt_path);
            return;
        }
    }
    printf("FDT: Copied %s controller defaults\n", adt_path);
}

/* Publish the complete USB3 bundle or none of it, preserving USB2 fallback. */
static void dt_copy_t8132_usb3_tunables(void *dt, int adt_node, int fdt_node)
{
    fdt_delprop(dt, fdt_node, atc_tunable_t8132_usb3_dp.fdt_name);
    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8132_usb3); i++)
        fdt_delprop(dt, fdt_node, atc_tunables_t8132_usb3[i].fdt_name);

    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8132_usb3); i++) {
        const struct adt_tunable_info *group = &atc_tunables_t8132_usb3[i];
        u32 len;
        const void *raw = adt_getprop(adt, adt_node, group->adt_name, &len);

        if (group->required && (!raw || !len))
            goto cleanup;
        if (dt_append_atc_tunable(dt, adt_node, fdt_node, group))
            goto cleanup;
    }
    printf("FDT: Copied T8132 USB3 calibration\n");

    /* Missing or malformed AUX data must not discard a complete USB bundle. */
    u32 len;
    const struct adt_tunable_info *dp = &atc_tunable_t8132_usb3_dp;
    const void *raw = adt_getprop(adt, adt_node, dp->adt_name, &len);

    if (!raw || !len || dt_append_atc_tunable(dt, adt_node, fdt_node, dp)) {
        fdt_delprop(dt, fdt_node, dp->fdt_name);
        printf("FDT: T8132 multifunction calibration unavailable\n");
    }
    return;

cleanup:
    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8132_usb3); i++)
        fdt_delprop(dt, fdt_node, atc_tunables_t8132_usb3[i].fdt_name);
    printf("FDT: T8132 USB3 calibration incomplete; preserving USB2 fallback\n");
}

static void dt_copy_atc_tunables(void *dt, const char *adt_path, const char *dt_alias, int port)
{
    int ret;
    const struct adt_tunable_info *tunables;
    size_t tunable_count;
    bool lanes_optional = atc_lanes_optional(port);
    struct atc_absent absent = {0};

    const char *fdt_path = fdt_get_alias(dt, dt_alias);
    if (fdt_path == NULL) {
        printf("FDT: Unable to find alias %s\n", dt_alias);
        return;
    }

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0) {
        printf("FDT: Unable to find path %s for alias %s\n", fdt_path, dt_alias);
        return;
    }

    int adt_node = adt_path_offset(adt, adt_path);
    dt_export_j700_atc(dt, adt_node, fdt_node);
    if (adt_node < 0)
        return;

    /* Any T6040-type PHY, whatever its ADT compatible says: the lists go by data. */
    if (!fdt_node_check_compatible(dt, fdt_node, "apple,t6040-atcphy")) {
        dt_copy_t6040_phy_tunables(dt, adt_node, fdt_node, adt_path, port);
        dt_copy_drd_default_tunables(dt, port, dt_alias);
        return;
    }

    /*
     * Any T8132 PHY, whatever the board: a PHY whose ADT node has the whole USB3 bundle gets
     * it, one that lacks a group keeps its USB2 fallback.
     */
    if (!fdt_node_check_compatible(dt, fdt_node, "apple,t8132-atcphy") &&
        adt_is_compatible_at(adt, adt_node, "atc-phy,t8132", 0)) {
        dt_copy_t8132_usb3_tunables(dt, adt_node, fdt_node);
        dt_copy_drd_default_tunables(dt, port, dt_alias);
        return;
    }

    if (!fdt_node_check_compatible(dt, fdt_node, "apple,t6030-atcphy-dp")) {
        if (adt_is_compatible_at(adt, adt_node, "atc-phy,t8122", 0))
            dt_copy_atc_t6030_dp_tunables(dt, adt_node, fdt_node, adt_path);
        return;
    }

    ret = dt_append_fuses(dt, adt_node, fdt_node, port);
    if (ret) {
        printf("kboot: Unable to copy ATC fuses for %s - USB3/Thunderbolt will not work\n",
               adt_path);
        goto cleanup;
    }

    if (adt_is_compatible_at(adt, adt_node, "atc-phy,t8152", 0)) {
        if (fdt_getprop(dt, fdt_node, "apple,fixed-usb3", NULL)) {
            tunables = atc_tunables_t8152_usb3;
            tunable_count = ARRAY_SIZE(atc_tunables_t8152_usb3);
        } else {
            tunables = atc_tunables_t8152_cio;
            tunable_count = ARRAY_SIZE(atc_tunables_t8152_cio);
        }
    } else if (adt_is_compatible_at(adt, adt_node, "atc-phy,t8130", 0)) {
        tunables = atc_tunables_t8130;
        tunable_count = ARRAY_SIZE(atc_tunables_t8130);
    } else if (adt_is_compatible_at(adt, adt_node, "atc-phy,t8142", 0) ||
               adt_is_compatible_at(adt, adt_node, "atc-phy,t8122", 0) ||
               adt_is_compatible_at(adt, adt_node, "atc-phy,t8132", 0)) {
        tunables = &atc_tunables_t8122[0];
        tunable_count = sizeof(atc_tunables_t8122) / sizeof(*atc_tunables_t8122);
    } else {
        tunables = &atc_tunables[0];
        tunable_count = sizeof(atc_tunables) / sizeof(*atc_tunables);
    }

    for (size_t i = 0; i < tunable_count; ++i) {
        if (lanes_optional && atc_lane_tunable(&tunables[i]) &&
            !adt_getprop(adt, adt_node, tunables[i].adt_name, NULL)) {
            atc_note_absent(&absent, tunables[i].adt_name);
            continue;
        }
        if (chip_id == T8140 && !fdt_node_check_compatible(dt, 0, "apple,j700") &&
            !strcmp(tunables[i].fdt_name, "apple,tunable-axi2af"))
            continue;
        ret = dt_append_atc_tunable(dt, adt_node, fdt_node, &tunables[i]);
        if (ret)
            goto cleanup;
    }
    if (absent.count)
        printf("kboot: %s: %d optional lane tunables absent (%s); common tunables passed\n",
               adt_path, absent.count, absent.list);

    if (adt_is_compatible_at(adt, adt_node, "atc-phy,t8142", 0) ||
        adt_is_compatible_at(adt, adt_node, "atc-phy,t8122", 0) ||
        adt_is_compatible_at(adt, adt_node, "atc-phy,t8132", 0)) {
        static const char *fdt_names[] = {"apple,tunable-lane0-cio", "apple,tunable-lane1-cio"};
        static const u32 lane_offsets[] = {0x9000, 0x10000};
        for (size_t i = 0; i < 2; i++) {
            /* A lane without its CIO tunables gets none */
            if (lanes_optional && !fdt_getprop(dt, fdt_node, fdt_names[i], NULL))
                continue;
            if (fdt_appendprop_u32(dt, fdt_node, fdt_names[i],
                                   lane_offsets[i] + AUSPMA_RX_TOP_PMAFSM_RX_CTRL) < 0)
                goto cleanup;
            if (fdt_appendprop_u32(dt, fdt_node, fdt_names[i],
                                   AUSPMA_RX_TOP_PMAFSM_RX_CTRL_EQ_CDRLOCK_ON_START) < 0)
                goto cleanup;
            if (fdt_appendprop_u32(dt, fdt_node, fdt_names[i], 0) < 0)
                goto cleanup;
        }
    }
    /*
     * For backwards compatibility with downstream drivers copy apple,tunable-common-b to
     * apple,tunable-common.
     * Don't remove this before 2027-01-01.
     */
    int prop_len;
    const void *tunable_common_b_fdt =
        fdt_getprop(dt, fdt_node, "apple,tunable-common-b", &prop_len);
    if (!tunable_common_b_fdt) {
        printf("kboot: Unable to find apple,tunable-common-b for %s\n", adt_path);
        goto cleanup;
    }

    void *tunable_common_b = malloc(prop_len);
    if (!tunable_common_b) {
        printf("kboot: Unable to copy apple,tunable-common-b to apple,tunable-common for %s\n",
               adt_path);
        goto cleanup;
    }
    memcpy(tunable_common_b, tunable_common_b_fdt, prop_len);

    ret = fdt_setprop(dt, fdt_node, "apple,tunable-common", tunable_common_b, prop_len);
    free(tunable_common_b);
    if (ret) {
        printf("kboot: Unable to copy apple,tunable-common-b to apple,tunable-common for %s\n",
               adt_path);
        goto cleanup;
    }

    if (adt_is_compatible_at(adt, adt_node, "atc-phy,t8152", 0) &&
        !fdt_getprop(dt, fdt_node, "apple,fixed-usb3", NULL))
        dt_copy_t8152_cio_usb3_tunables(dt, adt_node, fdt_node, adt_path);

    dt_copy_drd_default_tunables(dt, port, dt_alias);
    return;

cleanup:
    /*
     * USB3 and Thunderbolt won't work if something went wrong. Clean up to make
     * sure we don't leave half-filled properties around so that we can at least
     * try to boot with USB2 support only.
     */
    for (size_t i = 0; i < sizeof(atc_tunables) / sizeof(*atc_tunables); ++i)
        fdt_delprop(dt, fdt_node, atc_tunables[i].fdt_name);
    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8122); i++)
        fdt_delprop(dt, fdt_node, atc_tunables_t8122[i].fdt_name);
    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8152_cio); i++)
        fdt_delprop(dt, fdt_node, atc_tunables_t8152_cio[i].fdt_name);
    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8152_usb3); i++)
        fdt_delprop(dt, fdt_node, atc_tunables_t8152_usb3[i].fdt_name);
    for (size_t i = 0; i < ARRAY_SIZE(atc_tunables_t8130); i++)
        if (chip_id != T8140 || fdt_node_check_compatible(dt, 0, "apple,j700") ||
            strcmp(atc_tunables_t8130[i].fdt_name, "apple,tunable-axi2af"))
            fdt_delprop(dt, fdt_node, atc_tunables_t8130[i].fdt_name);
    fdt_delprop(dt, fdt_node, "apple,tunable-common-a");
    fdt_delprop(dt, fdt_node, "apple,tunable-common");

    printf("FDT: Unable to setup ATC tunables for %s - USB3/Thunderbolt will not work\n", adt_path);
}

/* T6040 uses separate register resources for these tables. */
/*
 * The J614s, J614c and J616c keep this node-path table: besides the PHY lists (the first nine of
 * t6040_phy_lists and its pipehandler and USB2 host lists, on the same windows, but all required
 * here) it carries the usb-drdN controller lists, the USB2 device pair, the ports' status and the
 * J614s HDMI PHY, and exports no CIO lists. Their device trees have no atcphyN aliases, so the
 * by-data path never sees them.
 */
struct j614s_atc_tunable {
    char adt_name[31], fdt_name[27], resource[12];
    u32 bias, window, limit;
    bool controller_source, controller_target;
};

static const struct j614s_atc_tunable j614s_atc_tunables[] = {
    {"tunable_ATC0AXI2AF", "apple,tunable-axi2af", "axi2af", 0, 0, 0, false, false},
    {"tunable_ATC_FABRIC", "apple,tunable-fabric", "fabric", 0, 0, 0, false, false},
    {"tunable_ATC_COMMON_CFG", "apple,tunable-common-cfg", "common-cfg", 0, 0, 0, false, false},
    {"tunable_ATC0AXI2AF_LIOA", "apple,tunable-axi2af-lioa", "axi2af-lioa", 0, 0, 0, false, false},
    {"tunable_LN0_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane0", "core", 0xd000, 0, 0, false, false},
    {"tunable_LN1_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane1", "core", 0x1d000, 0, 0, false, false},
    {"tunable_AUS40CMN_SHM", "apple,tunable-aus40cmn-shm", "core", 0xa00, 0, 0, false, false},
    {"tunable_AUSPLL_CORE", "apple,tunable-auspll", "core", 0x3200, 0, 0, false, false},
    {"tunable_CIO4PLL_CORE", "apple,tunable-cio4pll", "core", 0x3a00, 0, 0, false, false},
    {"tunable_USB2PHY_HOST", "apple,tunable-usb2-host", "bank0", 0, 0, 0, false, false},
    {"tunable_PIPE_HANDLER_DEFAULT", "apple,tunable-pipehandler", "pipehandler", 0, 0, 0, true,
     false},
    {"tunable_DRD_USB31_GBL_DEFAULT", "apple,tunable-gbl-default", "dwc3-core", 0, 0xc100, 0x600,
     true, true},
    {"tunable_DRD_USB31_GBL_HOST", "apple,tunable-gbl-host", "dwc3-core", 0, 0xc100, 0x600, true,
     true},
    {"tunable_DRD_USB31_DBG_DEFAULT", "apple,tunable-dbg", "dwc3-apple", 0, 0xb00, 0x800, true,
     true},
    {"tunable_DRD_USB31_CFG_HOST", "apple,tunable-cfg-host", "drd-cfg", 0, 0, 0, true, true},
    {"tunable_LINK_REGS_DEFAULT", "apple,tunable-link", "dwc3-apple", 0, 0x300, 0x800, true, true},
};

static bool j614s_hdmi_ready;
static const char *const j614s_phys[] = {"/phy@382a90000", "/phy@38aa90000", "/phy@392a90000",
                                         "/phy@39aa90000"};

bool kboot_j614s_hdmi_ready(void)
{
    return j614s_hdmi_ready;
}
static const char *const j614s_controllers[] = {"/usb@382280000", "/usb@38a280000",
                                                "/usb@392280000"};

static int j614s_resource_size(void *dt, int node, const char *name, u64 *size)
{
    int parent = fdt_parent_offset(dt, node), len;
    int index = fdt_stringlist_search(dt, node, "reg-names", name);
    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
    if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2 ||
        index < 0 || !reg || len < 0 || len % 16 || (u32)index >= (u32)len / 16)
        return -1;
    *size = fdt64_ld(reg + 2 * index + 1);
    return *size ? 0 : -1;
}

/*
 * Optional USB2 device mode pair (Linux phy-apple-t6040-usb2): export both lists on bank0 or
 * neither, clearing any stale properties. Missing or invalid ADT lists omit the pair without
 * disabling the port so USB2 host and USB3 stay usable; only an FDT write error fails the port.
 */
static int j614s_export_usb2_device_pair(void *dt, int port, int src, const char *phy_path)
{
    static const char names[][2][27] = {
        {"tunable_USB2PHY_DFLT", "apple,tunable-usb2-default"},
        {"tunable_USB2PHY_DEV", "apple,tunable-usb2-device"},
    };
    int phy = fdt_path_offset(dt, phy_path);
    u64 size;
    if (phy < 0 || j614s_resource_size(dt, phy, "bank0", &size))
        return -1;

    for (size_t i = 0; i < ARRAY_SIZE(names); i++) {
        int ret = fdt_delprop(dt, phy, names[i][1]);
        if (ret && ret != -FDT_ERR_NOTFOUND)
            return -1;
    }

    const char *missing = NULL, *invalid = NULL;
    for (size_t i = 0; i < ARRAY_SIZE(names) && !missing && !invalid; i++) {
        u32 plen;
        const struct atc_tunable *list = adt_getprop(adt, src, names[i][0], &plen);
        if (!list || !plen)
            missing = names[i][0];
        else if (plen % sizeof(*list))
            invalid = names[i][0];
        /* Keep in step with dt_append_atc_tunable()'s size, alignment, and bounds checks. */
        for (u32 j = 0; !missing && !invalid && j < plen / sizeof(*list); j++)
            if (list[j].size != 32 || list[j].offset % 4 || (u64)list[j].offset + 4 > size)
                invalid = names[i][0];
    }
    if (missing || invalid) {
        printf("FDT: ATC%d: %s %s, USB2 device tunables omitted\n", port,
               missing ? "no" : "invalid", missing ? missing : invalid);
        return 0;
    }

    for (size_t i = 0; i < ARRAY_SIZE(names); i++) {
        struct adt_tunable_info info = {
            .reg_offset = 0,
            .reg_size = size > 0xffffffffu ? 0xffffffffu : (u32)size,
            .required = true,
        };
        strncpy(info.adt_name, names[i][0], sizeof(info.adt_name) - 1);
        strncpy(info.fdt_name, names[i][1], sizeof(info.fdt_name) - 1);
        phy = fdt_path_offset(dt, phy_path);
        if (phy < 0 || dt_append_atc_tunable(dt, src, phy, &info))
            return -1;
    }
    return 0;
}

static int j614s_export_atc(void *dt, int port)
{
    char adt_path[32];
    const char *phy_path = j614s_phys[port];
    const char *usb_path = port < 3 ? j614s_controllers[port] : NULL;
    int phy, usb = -1, source, usb_source = -1;

    phy = fdt_path_offset(dt, phy_path);
    snprintf(adt_path, sizeof(adt_path), "/arm-io/atc-phy%d", port);
    source = adt_path_offset(adt, adt_path);
    if (phy < 0 || source < 0 || fdt_node_check_compatible(dt, phy, "apple,t6040-atcphy"))
        return -1;
    if (port == 3) {
        int len;
        const char *status = fdt_getprop(dt, phy, "status", &len);
        if (!status || len != sizeof("disabled") || memcmp(status, "disabled", len))
            return -1;
    } else {
        usb = fdt_path_offset(dt, usb_path);
        snprintf(adt_path, sizeof(adt_path), "/arm-io/usb-drd%d", port);
        usb_source = adt_path_offset(adt, adt_path);
        if (usb < 0 || usb_source < 0 || fdt_node_check_compatible(dt, usb, "apple,t6040-dwc3"))
            return -1;
    }
    size_t count = port == 3 ? 9 : ARRAY_SIZE(j614s_atc_tunables);
    for (size_t i = 0; i < count; i++) {
        const struct j614s_atc_tunable *item = &j614s_atc_tunables[i];
        const char *target_path = item->controller_target ? usb_path : phy_path;
        int target = fdt_path_offset(dt, target_path);
        int src = item->controller_source ? usb_source : source;
        u64 size;
        u32 len;
        if (target < 0 || j614s_resource_size(dt, target, item->resource, &size) ||
            item->window > size || (item->limit && item->limit > size - item->window) ||
            item->bias >= (item->limit ? item->limit : size - item->window) ||
            !adt_getprop(adt, src, item->adt_name, &len) || !len)
            return -1;
        u64 span = (item->limit ? item->limit : size - item->window) - item->bias;
        struct adt_tunable_info info = {
            .reg_offset = item->bias,
            .reg_size = span > 0xffffffffu ? 0xffffffffu : (u32)span,
            .required = true,
        };
        strncpy(info.adt_name, item->adt_name, sizeof(info.adt_name) - 1);
        strncpy(info.fdt_name, item->fdt_name, sizeof(info.fdt_name) - 1);
        int ret = fdt_delprop(dt, target, item->fdt_name);
        if ((ret && ret != -FDT_ERR_NOTFOUND) || dt_append_atc_tunable(dt, src, target, &info))
            return -1;
    }
    if (port == 3)
        return 0; /* The PMP-aware display gate owns PHY power. */
    if (j614s_export_usb2_device_pair(dt, port, source, phy_path))
        return -1;
    phy = fdt_path_offset(dt, phy_path);
    if (phy < 0 || fdt_setprop_string(dt, phy, "status", "okay"))
        return -1;
    usb = fdt_path_offset(dt, usb_path);
    return usb < 0 ? -1 : fdt_setprop_string(dt, usb, "status", "okay");
}

/*
 * The other T6040 laptops (J616s) keep the ATC tunables their device tree describes, but the
 * USB2 default and device lists that Linux needs to run a port as a USB device exist only in
 * the ADT. Add those two lists, and nothing else, to each USB PHY whose bank0 is a register
 * window of the matching ADT atc-phyN. A port that does not match, or lacks a list, keeps its
 * device tree as it is and still runs as a host.
 */
static void t6040_export_usb2_device_tunables(void *dt)
{
    static const char names[][2][27] = {
        {"tunable_USB2PHY_DFLT", "apple,tunable-usb2-default"},
        {"tunable_USB2PHY_DEV", "apple,tunable-usb2-device"},
    };

    for (int port = 0; port < 3; port++) {
        char path[24];
        int trace[8] = {0}, len;
        int phy = fdt_path_offset(dt, j614s_phys[port]);

        snprintf(path, sizeof(path), "/arm-io/atc-phy%d", port);
        int src = adt_path_offset_trace(adt, path, trace);
        if (phy < 0 || src < 0 || fdt_node_check_compatible(dt, phy, "apple,t6040-atcphy"))
            continue;

        int parent = fdt_parent_offset(dt, phy);
        int index = fdt_stringlist_search(dt, phy, "reg-names", "bank0");
        const fdt64_t *reg = fdt_getprop(dt, phy, "reg", &len);
        if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2 ||
            index < 0 || !reg || len < 0 || len % 16 || index >= len / 16)
            continue;
        u64 bank = fdt64_ld(reg + 2 * index), size = fdt64_ld(reg + 2 * index + 1);

        bool mapped = false;
        for (int i = 0; i < 32 && !mapped; i++) {
            u64 addr, rsize;
            if (adt_get_reg(adt, trace, "reg", i, &addr, &rsize))
                break;
            mapped = addr == bank && rsize >= size;
        }
        if (!mapped || !size) {
            printf("FDT: T6040 ATC%d: bank0 is not an atc-phy%d window, no USB2 device tunables\n",
                   port, port);
            continue;
        }

        /* Check both lists before touching the node: replace the pair, or leave it alone. */
        const char *missing = NULL, *invalid = NULL;
        for (size_t i = 0; i < ARRAY_SIZE(names) && !missing && !invalid; i++) {
            u32 plen;
            const struct atc_tunable *list = adt_getprop(adt, src, names[i][0], &plen);
            if (!list || !plen)
                missing = names[i][0];
            else if (plen % sizeof(*list))
                invalid = names[i][0];
            for (u32 j = 0; !missing && !invalid && j < plen / sizeof(*list); j++)
                if (list[j].size != 32 || list[j].offset % 4 || (u64)list[j].offset + 4 > size)
                    invalid = names[i][0];
        }
        if (missing || invalid) {
            printf("FDT: T6040 ATC%d: %s %s, USB2 device tunables left as in the DT\n", port,
                   missing ? "no" : "invalid", missing ? missing : invalid);
            continue;
        }

        int ret = 0;
        for (size_t i = 0; i < ARRAY_SIZE(names) && !ret; i++) {
            struct adt_tunable_info info = {
                .reg_offset = 0,
                .reg_size = size > 0xffffffffu ? 0xffffffffu : (u32)size,
                .required = true,
            };
            strncpy(info.adt_name, names[i][0], sizeof(info.adt_name) - 1);
            strncpy(info.fdt_name, names[i][1], sizeof(info.fdt_name) - 1);
            ret = fdt_delprop(dt, phy, names[i][1]);
            if (!ret || ret == -FDT_ERR_NOTFOUND)
                ret = dt_append_atc_tunable(dt, src, phy, &info);
        }
        if (ret) {
            /* Only an FDT write can fail here; never leave half a pair behind. */
            for (size_t i = 0; i < ARRAY_SIZE(names); i++)
                fdt_delprop(dt, phy, names[i][1]);
            printf("FDT: T6040 ATC%d: FDT write failed, no USB2 device tunables\n", port);
            continue;
        }
        printf("FDT: T6040 ATC%d USB2 device tunables: default + device\n", port);
    }
}

/*
 * T6050 combo PHY: each list is applied to one bank, which is the ADT reg[] entry of atc-phyN it
 * belongs to (usb-drdN reg[3] for the PIPE handler, the last list). Core banks start at an
 * offset in "core". The pairing is the Linux driver's (atc-t6050-combo.h).
 */
struct t6050_atc_tunable {
    char adt_name[31], fdt_name[29], res[12];
    u8 reg;
    u32 offset;
};

#ifdef __clang__
#define T6050_ATC_MINSIZE __attribute__((minsize))
#else
#define T6050_ATC_MINSIZE
#endif
#define T6050_ATC      T6050_ATC_MINSIZE AURA_XTEXT
#define T6050_ATC_INIT T6050_ATC_MINSIZE AURA_XTEXT

static const struct t6050_atc_tunable t6050_atc_tunables[] = {
    {"tunable_ATC0AXI2AF", "apple,tunable-axi2af", "axi2af", 41, 0},
    {"tunable_ATC_FABRIC", "apple,tunable-fabric", "fabric", 40, 0},
    {"tunable_ATC_COMMON_CFG", "apple,tunable-common-cfg", "common-cfg", 43, 0},
    {"tunable_ATC0AXI2AF_LIOA", "apple,tunable-lioa", "lioa", 42, 0},
    {"tunable_LN0_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane0-rx-clock", "core", 20, 0xd000},
    {"tunable_LN1_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane1-rx-clock", "core", 29, 0x1d000},
    {"tunable_LN0_RX_EQ_DFLT", "apple,tunable-lane0-rx-eq", "core", 18, 0xb000},
    {"tunable_LN1_RX_EQ_DFLT", "apple,tunable-lane1-rx-eq", "core", 27, 0x1b000},
    {"tunable_AUSPLL_CORE", "apple,tunable-auspll", "core", 8, 0x3200},
    {"tunable_AUS40CMN_SHM", "apple,tunable-aus40cmn-shm", "core", 5, 0xa00},
    {"tunable_CIO4PLL_CORE", "apple,tunable-cio4pll", "core", 10, 0x3a00},
    {"tunable_USB2PHY_DFLT", "apple,tunable-usb2-default", "usb2phy", 0, 0},
    {"tunable_USB2PHY_HOST", "apple,tunable-usb2-host", "usb2phy", 0, 0},
    {"tunable_PIPE_HANDLER_DEFAULT", "apple,tunable-pipe-default", "pipehandler", 3, 0},
};

/*
 * A fixed DisplayPort PHY (apple,t6050-dp-phy: an ATC without a USB side, such as the HDMI
 * port's) takes the first nine: no CIO, USB2 or PIPE tables.
 */
#define T6050_ATC_DP_TUNABLES 9

/* In .rodata.xtext (types.h): Stage 1's .text has no room left */
static T6050_ATC int t6050_export_atc(void *dt, int node, u32 port, bool dp)
{
    char path[24];
    int trace[2][8], src[2], len, parent = fdt_parent_offset(dt, node);
    u32 plen = 0, dlen = 0;
    size_t count = dp ? T6050_ATC_DP_TUNABLES : ARRAY_SIZE(t6050_atc_tunables);

    if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2)
        return -1;
    for (int i = 0; i < (dp ? 1 : 2); i++) {
        snprintf(path, sizeof(path), i ? "/arm-io/usb-drd%u" : "/arm-io/atc-phy%u", port);
        src[i] = adt_path_offset_trace(adt, path, trace[i]);
        if (src[i] < 0)
            return -1;
    }
    if (!adt_is_compatible_at(adt, src[0], "atc-phy,t6050", 0))
        return -1;
    /* usb-drdN must be the controller of atc-phyN */
    const u32 *phandle = adt_getprop(adt, src[0], "AAPL,phandle", &plen);
    const u32 *phy = dp ? NULL : adt_getprop(adt, src[1], "atc-phy-parent", &dlen);
    if (!dp && (!phandle || !phy || plen != 4 || dlen != 4 || *phandle != *phy))
        return -1;

    for (size_t i = 0; i < count; i++) {
        const struct t6050_atc_tunable *t = &t6050_atc_tunables[i];
        bool drd = !dp && i == ARRAY_SIZE(t6050_atc_tunables) - 1;
        int index = fdt_stringlist_search(dt, node, "reg-names", t->res);
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        u64 base, size;

        if (index < 0 || !reg || len % 16 || index >= len / 16)
            return -1;
        u64 bank = fdt64_ld(reg + 2 * index) + t->offset, end = fdt64_ld(reg + 2 * index + 1);
        /* The DT bank must be the ADT reg the list belongs to */
        if (adt_get_reg(adt, trace[drd], "reg", t->reg, &base, &size) || base != bank ||
            t->offset >= end)
            return -1;
        u64 span = min(size, end - t->offset);
        struct adt_tunable_info info = {
            .reg_offset = 0,
            .reg_size = span > 0xffffffffu ? 0xffffffffu : (u32)span,
            .required = true,
        };
        strncpy(info.adt_name, t->adt_name, sizeof(info.adt_name) - 1);
        strncpy(info.fdt_name, t->fdt_name, sizeof(info.fdt_name) - 1);
        if (dt_append_atc_tunable(dt, src[drd], node, &info))
            return -1;
    }
    return 0;
}

static T6050_ATC_INIT void t6050_clear_atc(void *dt, int node)
{
    for (size_t i = 0; i < ARRAY_SIZE(t6050_atc_tunables); i++)
        fdt_delprop(dt, node, t6050_atc_tunables[i].fdt_name);
}

/*
 * Port 0 (the left-back port) is also the debug link: the DockChannel console a debug host reads
 * and aura's USB proxy. A debug boot is one in which kboot keeps the console on the debug UART
 * (aura-debug, aura-console, or a debugusb host on the DockChannel console).
 */
static T6050_ATC_INIT bool t6050_debug_boot(void)
{
    if (aura_debug_enabled() || aura_console_enabled())
        return true;
#ifdef DEBUGUSB_PROXY
    if (dockchannel_uart_host_seen())
        return true;
#endif
    return false;
}

static T6050_ATC_INIT bool t6050_phy_enabled(void *dt, int node)
{
    int len;
    const char *status = fdt_getprop(dt, node, "status", &len);

    return !status || !strcmp(status, "okay") || !strcmp(status, "ok");
}

/*
 * All or nothing per port; on failure the PHY is left without tunables, as before. In
 * .rodata.xtext (types.h, via T6050_ATC), as t6050_export_atc: Stage 1's .init ends just under
 * the 2 KiB step that would move .text up.
 */
static T6050_ATC_INIT void t6050_setup_atc(void *dt)
{
    static const char *const compat[] = {"apple,t6050-combo-phy", "apple,t6050-dp-phy"};

    for (int c = 0; c < 2; c++) {
        int node = -1;

        while ((node = fdt_node_offset_by_compatible(dt, node, compat[c])) >= 0) {
            int len;
            const fdt32_t *index = fdt_getprop(dt, node, "apple,port-index", &len);
            u32 port = index && len == 4 ? fdt32_ld(index) : 0;

            /*
             * A combo PHY only when the tree hands its port to the OS (apple,guest-port-reserved):
             * port 0 carries aura's debug link unless the tree takes it. A DP PHY (an HDMI port's
             * ATC, no USB side) is never port 0.
             */
            if (!index || len != 4 || port > 5 ||
                (c ? !port : !fdt_getprop(dt, node, "apple,guest-port-reserved", NULL)))
                continue;
            /*
             * Port 0's tables only go to a PHY the device tree enables (the K boards; J714s keeps
             * it disabled for its handoff group and is not touched). On a debug boot the PHY is
             * left without tables, including any the input carried, so the OS PHY driver does not
             * bind and the port stays as the debug host left it.
             */
            if (!port && !t6050_phy_enabled(dt, node))
                continue;
            if (!port && t6050_debug_boot()) {
                t6050_clear_atc(dt, node);
                printf("FDT: T6050 ATC0 kept for the debug link: no tunables\n");
                continue;
            }
            t6050_clear_atc(dt, node);
            bool ok = !t6050_export_atc(dt, node, port, c);
            if (!ok)
                t6050_clear_atc(dt, node);
            printf("FDT: T6050 ATC%u %stunables %s\n", port, c ? "DP PHY " : "",
                   ok ? "copied" : "unavailable");
        }
    }
}

/*
 * Linux supplies a disabled ATC0 group, never an ownership assertion or fixed
 * per-machine PHY calibration. Publish only a complete, late handoff. The
 * shared AOP GPIO provider stays on; release just the router's LSTX pin.
 */
int kboot_handoff_atc0(void *dt, int capacity, bool (*quiescent)(void))
{
    fdt32_t handles[32], gpio_ranges[34];
    int len, count, phy = -1, router = -1, pinctrl, gpio_len = 0;
    u32 phy_handle = 0, gpio_handle;
    bool covered = false;

    int handoff = fdt_path_offset(dt, "/firmware/atc0-handoff");
    if (handoff < 0)
        return 0;
    bool generic = !fdt_node_check_compatible(dt, handoff, "apple,atc-handoff");
    if (!generic && fdt_node_check_compatible(dt, handoff, "apple,j714s-atc0-handoff"))
        return 0;
    const fdt32_t *group = fdt_getprop(dt, handoff, "apple,devices", &len);
    if (!group || len <= 0 || len % 4 || len > (int)sizeof(handles))
        return -1;
    count = len / 4;
    memcpy(handles, group, len);
    for (int i = 0; i < count; i++) {
        u32 handle = fdt32_to_cpu(handles[i]);
        int node = fdt_node_offset_by_phandle(dt, handle), slen;
        if (node < 0)
            return -1;
        const char *status = fdt_getprop(dt, node, "status", &slen);
        if (!status || slen != 9 || memcmp(status, "disabled", 9))
            return -1;
        for (int j = 0; j < i; j++)
            if (handles[j] == handles[i])
                return -1;
        if (!fdt_node_check_compatible(dt, node, "apple,t6050-combo-phy")) {
            const fdt32_t *port = fdt_getprop(dt, node, "apple,port-index", &slen);
            if (phy >= 0 || !port || slen != 4 || fdt32_to_cpu(*port))
                return -1;
            phy = node;
            phy_handle = handle;
        }
        if (!fdt_node_check_compatible(dt, node, "apple,t6050-usb4-acio")) {
            if (router >= 0)
                return -1;
            router = node;
        }
    }
    if (phy < 0 || router < 0)
        return -1;
    /* The first binding named the group only. The generic one names its PHY too. */
    const fdt32_t *owner = fdt_getprop(dt, handoff, "apple,phy", &len);
    if (owner ? (len != 4 || fdt32_ld(owner) != phy_handle) : generic)
        return -1;
    const fdt32_t *gpio = fdt_getprop(dt, router, "lstx-gpios", &len);
    if (!gpio || len != 12)
        return -1;
    gpio_handle = fdt32_ld(gpio);
    /* Keep the exclusive end representable even for the last u32 pin. */
    u64 pin = fdt32_ld(gpio + 1);
    pinctrl = fdt_node_offset_by_phandle(dt, gpio_handle);
    if (pinctrl < 0)
        return -1;
    const fdt32_t *reserved = fdt_getprop(dt, pinctrl, "gpio-reserved-ranges", &len);
    if (!reserved || len <= 0 || len % 8 || len > 16 * 8)
        return -1;
    for (int i = 0; i < len / 4; i += 2) {
        u32 start = fdt32_to_cpu(reserved[i]), size = fdt32_to_cpu(reserved[i + 1]);
        u64 end = (u64)start + size;
        if (!size || end > 0x100000000ULL)
            return -1;
        if (start <= pin && end > pin) {
            if (covered)
                return -1;
            covered = true;
            if (start < pin) {
                gpio_ranges[gpio_len++] = cpu_to_fdt32(start);
                gpio_ranges[gpio_len++] = cpu_to_fdt32(pin - start);
            }
            if (end > pin + 1) {
                gpio_ranges[gpio_len++] = cpu_to_fdt32(pin + 1);
                gpio_ranges[gpio_len++] = cpu_to_fdt32(end - (pin + 1));
            }
        } else {
            gpio_ranges[gpio_len++] = reserved[i];
            gpio_ranges[gpio_len++] = reserved[i + 1];
        }
    }
    if (!covered)
        return -1;
    /* Never inspect hardware for a malformed group or a port still reserved by its producer. */
    if (!quiescent || !quiescent()) {
        printf("FDT: ATC0 reserved for producer/debug ownership\n");
        return 0;
    }
    if (capacity <= 0 || fdt_totalsize(dt) > (u32)capacity)
        return -1;
    void *scratch = malloc(capacity);
    if (!scratch)
        return 1;
    int ret = 1;
    if (fdt_open_into(dt, scratch, capacity))
        goto out;
    phy = fdt_node_offset_by_phandle(scratch, phy_handle);
    t6050_clear_atc(scratch, phy);
    if (t6050_export_atc(scratch, phy, 0, false) ||
        fdt_setprop(scratch, phy, "apple,guest-port-reserved", NULL, 0))
        goto out;
    pinctrl = fdt_node_offset_by_phandle(scratch, gpio_handle);
    if (fdt_setprop(scratch, pinctrl, "gpio-reserved-ranges", gpio_ranges, gpio_len * 4))
        goto out;
    for (int i = 0; i < count; i++) {
        int node = fdt_node_offset_by_phandle(scratch, fdt32_to_cpu(handles[i]));
        if (node < 0 || fdt_setprop_string(scratch, node, "status", "okay"))
            goto out;
    }
    if (fdt_pack(scratch))
        goto out;
    memcpy(dt, scratch, fdt_totalsize(scratch));
    printf("FDT: ATC0 handed over with per-machine PHY tables (%d nodes)\n", count);
    ret = 0;
out:
    free(scratch);
    if (ret)
        printf("FDT: ATC0 unavailable; disabled group retained\n");
    return ret;
}

/*
 * The M4 Max laptops (T6041 J614c and J616c) have the J614s's ATC: atc-phy,t6040
 * PHYs with the same tunable names on usb-drd0..2 and atc-phy0..3. Export the
 * USB ports' tunables the same way. Their HDMI PHY (port 3) keeps the tunables its
 * device tree describes, so it is left alone.
 */
static bool t6041_max_atc(void *dt)
{
    return chip_id == T6041 && ((adt_is_compatible(adt, 0, "J614cAP") &&
                                 !fdt_node_check_compatible(dt, 0, "apple,j614c")) ||
                                (adt_is_compatible(adt, 0, "J616cAP") &&
                                 !fdt_node_check_compatible(dt, 0, "apple,j616c")));
}

/* T8142 DP uses two banks outside the core; missing DP tuning leaves USB usable. */
static void dt_copy_t8142_dp_banks(void *dt, const char *adt_path, const char *alias)
{
    static const struct adt_tunable_info groups[] = {
        {"tunable_ATCAXI2AF_LIOA_IOA", "apple,tunable-dp-lioa", 0, 0x4000, true},
        {"tunable_ATC_COMMON_CFG", "apple,tunable-dp-common-config", 0, 0x4000, true},
    };
    static const char *const resources[] = {"lioa", "lpdptx"};
    int source = adt_path_offset(adt, adt_path);
    int node = fdt_path_offset(dt, alias);
    if (source < 0 || node < 0 || fdt_node_check_compatible(dt, node, "apple,t8142-atcphy"))
        return;
    int capacity = fdt_totalsize(dt);
    void *scratch = malloc(capacity);
    int ret = scratch ? fdt_open_into(dt, scratch, capacity) : -1;
    for (size_t i = 0; !ret && i < ARRAY_SIZE(groups); i++) {
        node = fdt_path_offset(scratch, alias);
        u64 span;
        u32 len;
        const void *input = adt_getprop(adt, source, groups[i].adt_name, &len);
        if (!input || !len || j614s_resource_size(scratch, node, resources[i], &span) ||
            span < groups[i].reg_size) {
            ret = -1;
            break;
        }
        ret = fdt_delprop(scratch, node, groups[i].fdt_name);
        if (ret == -FDT_ERR_NOTFOUND)
            ret = 0;
        node = fdt_path_offset(scratch, alias);
        if (!ret)
            ret = dt_append_atc_tunable(scratch, source, node, &groups[i]);
    }
    if (!ret)
        memcpy(dt, scratch, capacity);
    else {
        /* Withdraw both properties together without disturbing USB's lists. */
        for (size_t i = 0; i < ARRAY_SIZE(groups); i++) {
            node = fdt_path_offset(dt, alias);
            if (node >= 0)
                fdt_delprop(dt, node, groups[i].fdt_name);
        }
        printf("FDT: %s: DP bank tunables unavailable; keeping USB tuning\n", alias);
    }
    free(scratch);
}

int kboot_setup_atc(void *dt)
{
    char adt_path[32];
    char fdt_alias[32];
    bool t6041_max = t6041_max_atc(dt);

    if (fdt_node_offset_by_compatible(dt, -1, "apple,t6050-combo-phy") >= 0) {
        t6050_setup_atc(dt);
        return 0;
    }

    if ((chip_id == T6040 && board_id == 4 && adt_is_compatible(adt, 0, "J614sAP") &&
         !fdt_node_check_compatible(dt, 0, "apple,j614s")) ||
        t6041_max) {
        int capacity = fdt_totalsize(dt);
        void *scratch = malloc(capacity);
        j614s_hdmi_ready = false;
        for (size_t i = 0; i < ARRAY_SIZE(j614s_phys); i++) {
            if (t6041_max && i == 3)
                break;
            int ret = scratch ? fdt_open_into(dt, scratch, capacity) : -1;
            if (!ret)
                ret = j614s_export_atc(scratch, i);
            if (!ret) {
                memcpy(dt, scratch, capacity);
                if (i == 3)
                    j614s_hdmi_ready = true;
            } else {
                printf("FDT: %s ATC%zu tuning unavailable\n", t6041_max ? "T6041" : "J614s", i);
                int node = fdt_path_offset(dt, j614s_phys[i]);
                if (node >= 0 && fdt_setprop_string(dt, node, "status", "disabled")) {
                    free(scratch);
                    return -1;
                }
                node = i < 3 ? fdt_path_offset(dt, j614s_controllers[i]) : -1;
                if (node >= 0 && fdt_setprop_string(dt, node, "status", "disabled")) {
                    free(scratch);
                    return -1;
                }
            }
        }
        free(scratch);
        return 0;
    }
    t6040_export_usb2_device_tunables(dt);

    for (int i = 0; i < MAX_ATC_DEVS; ++i) {
        memset(adt_path, 0, sizeof(adt_path));
        snprintf(adt_path, sizeof(adt_path), "/arm-io/atc-phy%d", i);

        memset(fdt_alias, 0, sizeof(adt_path));
        snprintf(fdt_alias, sizeof(fdt_alias), "atcphy%d", i);

        dt_copy_atc_tunables(dt, adt_path, fdt_alias, i);
        dt_copy_t8142_dp_banks(dt, adt_path, fdt_alias);
    }

    return 0;
}
