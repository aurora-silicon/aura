/* SPDX-License-Identifier: MIT */

#include "hv_aic_alias.h"
#include "hv.h"
#include "soc.h"
#include "utils.h"

struct hv_aic_alias {
    u32 published;
    u32 physical;
};

/*
 * J813 (T8142) only.
 *
 * dockchannel-mtp carries the built-in keyboard and trackpad.  Its ADT
 * `interrupts` property is <1277>, read back from the live device tree on this
 * machine, and 1277 is not a legal Windows GSIV -- see hv_aic_alias.h.
 *
 * 995 is free.  Walking every ADT node that carries an `interrupts` property
 * gives 249 distinct lines in 32..1019, and none of them is 995; the whole
 * 990..999 block is unused.  That has to be checked rather than assumed,
 * because injection is otherwise the identity: a published number that is also
 * a live physical line would deliver some other device's interrupts to the
 * guest under this device's INTID.  J414s publishes 37..46 for its aliases,
 * but 37 is taken on this SoC, so those numbers are not portable here.
 *
 * m1n1's own reserved timer software IRQs sit at aic->nr_irq - 2 * 24 (the Mu ABI),
 * i.e. the very top of AIC space, so they cannot collide with a low published
 * number either.
 *
 * ans is the internal NVMe storage controller, and the same problem: its line
 * is `interrupts`[`nvme-interrupt-idx`] = interrupts[4] = 1155, also above the
 * arbiter's ceiling.  996 was picked by the same walk, re-run on this machine
 * for the ans work: 443 distinct lines appear in ADT `interrupts` properties,
 * 249 of them inside [32,1024), and 1155 is claimed by /arm-io/ans alone.  Of
 * the 980..999 block only 984 is taken, so 996 is free and sits next to the
 * mtp alias where both stay reviewable.  scratchpad adt_free_gsiv.py re-runs
 * the check; it is RAM-only, because a stray MMIO read latches an L2C error on
 * this SoC.
 */
/*
 * usb-drd0 is the LEFT Type-C port (atc-phy0 port-number 1; the proxy's own
 * cable is usb-drd1 / port-number 2, whose ADT nodes m1n1 removes from the
 * guest).  m1n1 already releases this controller to the guest in USB2 host
 * mode every boot -- "USB0: releasing controller for guest" -- so the only
 * thing missing for Windows is a devnode it can bind, and a GSIV it accepts.
 *
 * Its ADT `interrupts` is <1511 1512 1513 1514 1489>; 1511 is index 0, the
 * DWC3/xHCI controller interrupt, matching the single 777 that T8103's DSDT
 * published for the same node.  All five are above the arbiter's ceiling.
 *
 * 997 is free by the same ADT walk that picked 995 and 996: of 980..999 only
 * 984 is claimed, and no live physical line is 997 -- which has to be checked
 * rather than assumed, because injection is otherwise the identity and a
 * published number that is also a real line would deliver some other device's
 * interrupts under this INTID.
 */
/*
 * gfx-mbox (0x582608000, primary G17G GPU ASC) and gfx1-mbox (0x582e08000,
 * secondary G17G GPU ASC) carry recv-not-empty level-high lines 1126 and 1130
 * in t8142-j813-gpu.dtsi, both above the Windows 1020 GSIV arbiter ceiling.
 * 998 and 999 are free in the unused 990..999 block (same ADT walk as 995-997).
 *
 * dcp-mbox (0x286e08000) carries recv-not-empty level-high line 779 in
 * t8142-j813-display.dtsi, already below 1020; an identity entry grants
 * ownership in hv_aic_alias_is_owned() without consuming an extra alias slot.
 *
 * isp (0x4a0000000, ISP17a IPC mailbox 425; dart-isp0..2 fault 443) and ane
 * (0x420000000, H17 ANE engine 751/764; dart-ane0..2 fault 752) are likewise
 * below 1020 in t8142-j813-isp.dtsi and t8142-peripherals.dtsi, so identity
 * entries grant AIC routing ownership without consuming any alias slot.
 */
static const struct hv_aic_alias hv_aic_aliases_t8142[] = {
    {995, 1277}, /* dockchannel-mtp: keyboard + trackpad */
    {996, 1155}, /* ans: internal NVMe storage */
    {997, 1511}, /* usb-drd0: left-front Type-C port, xHCI host */
    {998, 1126}, /* gfx-mbox: primary G17G GPU ASC recv-not-empty */
    {999, 1130}, /* gfx1-mbox: secondary G17G GPU ASC recv-not-empty */
    {779, 779},  /* dcp-mbox: display coprocessor ASC recv-not-empty */
    {425, 425},  /* isp: ISP17a IPC mailbox */
    {443, 443},  /* dart-isp0..2: ISP DART fault */
    {751, 751},  /* ane: H17 Neural Engine primary IRQ */
    {764, 764},  /* ane: H17 Neural Engine secondary IRQ */
    {752, 752},  /* dart-ane0..2: ANE DART fault */
    /* USB-C / Ace3 SPMI / USB4 ACIO / TBT PCIe (all published GSIVs verified free in live J813 ADT) */
    {591, 591},  /* nub-spmi-a0: Ace3 SPMI controller IRQ (< 1020 identity) */
    {994, 1574}, /* usb-drd1: left-rear Type-C port, xHCI host */
    {993, 1515}, /* dart-usb0: USB0 DART fault */
    {992, 1578}, /* dart-usb1: USB1 DART fault */
    {991, 1550}, /* acio-cpu0: ACIO0 RTKit mailbox recv-not-empty */
    {976, 1551}, /* acio-cpu0: ACIO0 RTKit mailbox recv-empty */
    {990, 1531}, /* acio0: USB4/TBT NHI RX ring 0 */
    {989, 1519}, /* acio0: USB4/TBT NHI TX ring 0 */
    {978, 1532}, /* acio0: USB4/TBT NHI RX ring 1 */
    {977, 1520}, /* acio0: USB4/TBT NHI TX ring 1 */
    {988, 1546}, /* dart-acio0: ACIO0 DART fault */
    {987, 1500}, /* dart-apciec0: TBT PCIe0 DART fault */
    {986, 1499}, /* apciec0: TBT PCIe0 port 0 link/controller */
    {985, 1613}, /* acio-cpu1: ACIO1 RTKit mailbox recv-not-empty */
    {975, 1614}, /* acio-cpu1: ACIO1 RTKit mailbox recv-empty */
    {983, 1594}, /* acio1: USB4/TBT NHI RX ring 0 */
    {982, 1582}, /* acio1: USB4/TBT NHI TX ring 0 */
    {981, 1609}, /* dart-acio1: ACIO1 DART fault */
    {980, 1563}, /* dart-apciec1: TBT PCIe1 DART fault */
    {979, 1562}, /* apciec1: TBT PCIe1 port 0 link/controller */
    /* J704 only: no J813 or J815 ADT has line 1700.  Line 974 is free on the three boards (of
     * 940..1019 their ADTs use 940..942, 945..947, 969..971, 984, 1000..1004, 1015..1018). */
    {974, 1700}, /* usb-drd3: third Type-C port, xHCI host */
    /* apciec0 PCIe MSI vectors (live J813 ADT msi-vector-offset = 1741) */
    {950, 1741},
    {951, 1742},
    {952, 1743},
    {953, 1744},
    {954, 1745},
    {955, 1746},
    {956, 1747},
    {957, 1748},
};

/*
 * T6031 / J516c (M3 Max, AIC3, 2528 IRQs, m1n1 timer SWIRQs at [2400, 2528)).
 *
 * Walking every `interrupts` property in the live 27.2 J516c ADT
 * (adt-collection live/27.2/t6031-j516c.txt) shows 341 distinct lines in
 * [32, 1020) and that 985..997 are completely unused.
 *
 * - dockchannel-mtp uses physical line 676 (< 1020): identity entry for ownership.
 * - ans (NVMe) uses interrupts[4] = 2366 (< 2400 SWIRQ base): aliased to 996.
 * - usb-drd0/1/2 DWC3 lines 1362/1390/1418: aliased to 997/995/994.
 * - dcp recv-not-empty (1032), gfx-asc recv-not-empty (1246), uart0 (1303): aliased to 993/992/991.
 *   Note: T6031 mailbox ADT interrupts are listed [send-not-empty, send-empty, recv-not-empty, recv-empty],
 *   so recv-not-empty is index 2 (1032 for dcp_mbox, 1246 for agx_mbox), matching t6031-{dcp,gpu}.dtsi.
 */
static const struct hv_aic_alias hv_aic_aliases_t6031[] = {
    {676, 676},  /* dockchannel-mtp: keyboard + trackpad (below 1020 ceiling) */
    {996, 2366}, /* ans: internal NVMe storage */
    {997, 1362}, /* usb-drd0: Type-C port 0 xHCI host */
    {995, 1390}, /* usb-drd1: Type-C port 1 xHCI host */
    {994, 1418}, /* usb-drd2: Type-C port 2 xHCI host */
    {993, 1032}, /* dcp: display coprocessor ASC recv-not-empty */
    {992, 1246}, /* gfx-asc: G15C GPU ASC recv-not-empty */
    {991, 1303}, /* uart0: serial console */
    {983, 983},  /* ane0: H15 Neural Engine IRQ (< 1020 identity) */
    {984, 984},  /* dart-ane0: ANE DART fault (< 1020 identity) */
    {566, 566},  /* isp0: ISP15 IPC mailbox (below 1020 ceiling) */
    {571, 571},  /* dart-isp0..2: ISP DART fault (below 1020 ceiling) */
    /* USB-C / Ace3 SPMI / USB4 ACIO / TBT PCIe (verified free in live J516c ADT; avoids 983/984 ANE) */
    {763, 763},  /* nub-spmi-a0: Ace3 SPMI bus 0 (hpm0, hpm1) (< 1020 identity) */
    {765, 765},  /* nub-spmi-a1: Ace3 SPMI bus 1 (hpm2) (< 1020 identity) */
    {861, 861},  /* acio-cpu0: ACIO0 RTKit mailbox recv-empty (< 1020 identity) */
    {862, 862},  /* acio-cpu0: ACIO0 RTKit mailbox recv-not-empty (< 1020 identity) */
    {869, 869},  /* acio-cpu1: ACIO1 RTKit mailbox recv-empty (< 1020 identity) */
    {870, 870},  /* acio-cpu1: ACIO1 RTKit mailbox recv-not-empty (< 1020 identity) */
    {877, 877},  /* acio-cpu2: ACIO2 RTKit mailbox recv-empty (< 1020 identity) */
    {878, 878},  /* acio-cpu2: ACIO2 RTKit mailbox recv-not-empty (< 1020 identity) */
    {990, 1366}, /* dart-usb0: USB0 DART fault */
    {989, 1394}, /* dart-usb1: USB1 DART fault */
    {988, 1422}, /* dart-usb2: USB2 DART fault */
    {987, 1540}, /* acio0: USB4/TBT NHI TX ring 0 */
    {986, 1552}, /* acio0: USB4/TBT NHI RX ring 0 */
    {985, 1567}, /* dart-acio0: ACIO0 DART fault */
    {982, 1347}, /* apciec0: TBT PCIe0 port 0 link/controller */
    {981, 1348}, /* dart-apciec0: TBT PCIe0 DART fault */
    {980, 1588}, /* acio1: USB4/TBT NHI TX ring 0 */
    {979, 1600}, /* acio1: USB4/TBT NHI RX ring 0 */
    {977, 1615}, /* dart-acio1: ACIO1 DART fault */
    {976, 1375}, /* apciec1: TBT PCIe1 port 0 link/controller */
    {975, 1376}, /* dart-apciec1: TBT PCIe1 DART fault */
    {974, 1636}, /* acio2: USB4/TBT NHI TX ring 0 */
    {973, 1648}, /* acio2: USB4/TBT NHI RX ring 0 */
    {972, 1663}, /* dart-acio2: ACIO2 DART fault */
    {971, 1403}, /* apciec2: TBT PCIe2 port 0 link/controller */
    {970, 1404}, /* dart-apciec2: TBT PCIe2 DART fault */
    /*
     * apcie0 GICv2m PCIe MSI vectors (BCM4388 Wi-Fi/BT + GL9755 SDXC under FEAT_NV2 GICv3).
     * Live J516c 27.2 ADT walk confirms [131..157] has zero hardware lines, and T6031's
     * PORT_T602X_MSIMAP has 256 entries (0..255), so SPIs 136..151 are strictly < 256 and
     * disjoint from MSIMAP[0..31] used by bare-metal EL1 HalExtAppleInterruptController.
     */
    {136, 1854}, /* apcie0 MSI vector 0 */
    {137, 1855}, /* apcie0 MSI vector 1 */
    {138, 1856}, /* apcie0 MSI vector 2 */
    {139, 1857}, /* apcie0 MSI vector 3 */
    {140, 1858}, /* apcie0 MSI vector 4 */
    {141, 1859}, /* apcie0 MSI vector 5 */
    {142, 1860}, /* apcie0 MSI vector 6 */
    {143, 1861}, /* apcie0 MSI vector 7 */
    {144, 1862}, /* apcie0 MSI vector 8 */
    {145, 1863}, /* apcie0 MSI vector 9 */
    {146, 1864}, /* apcie0 MSI vector 10 */
    {147, 1865}, /* apcie0 MSI vector 11 */
    {148, 1866}, /* apcie0 MSI vector 12 */
    {149, 1867}, /* apcie0 MSI vector 13 */
    {150, 1868}, /* apcie0 MSI vector 14 */
    {151, 1869}, /* apcie0 MSI vector 15 */
};

/*
 * T8103 / J313 (M1, AIC1, nr_irq = 896) when booting in Software Virtual-EL2
 * (Hyper-V / GICv3 trap-all) mode. All peripheral GSIVs are identity-mapped
 * (< 896), and GICv2m SPIs 136..151 map to apcie0 port0 AIC1 MSI lines
 * 712..727 (PORT_MSIADDR=0xfffff040, PORT_MSIBASE=0, PORT_MSICFG=32 vecs ->
 * 704 + (msg_data & 31) = 712..727 for msg_data 136..151).
 */
static const struct hv_aic_alias hv_aic_aliases_t8103[] = {
    {590, 590}, /* ans: internal NVMe storage */
    {336, 336}, /* spi3: keyboard/trackpad SPI controller */
    {617, 617}, /* spi3: GPIO wake interrupt */
    {777, 777}, /* usb-drd0: Type-C port 0 xHCI host */
    {857, 857}, /* usb-drd1: Type-C port 1 xHCI host */
    {578, 578}, /* gfx-asc: G13G GPU ASC recv-not-empty */
    {430, 430}, /* dcp: display coprocessor ASC recv-not-empty */
    {445, 445}, /* dart-disp0/dart-dcp: T8020 display DART fault */
    {136, 712}, /* apcie0 GICv2m MSI vector 0 */
    {137, 713}, /* apcie0 GICv2m MSI vector 1 */
    {138, 714}, /* apcie0 GICv2m MSI vector 2 */
    {139, 715}, /* apcie0 GICv2m MSI vector 3 */
    {140, 716}, /* apcie0 GICv2m MSI vector 4 */
    {141, 717}, /* apcie0 GICv2m MSI vector 5 */
    {142, 718}, /* apcie0 GICv2m MSI vector 6 */
    {143, 719}, /* apcie0 GICv2m MSI vector 7 */
    {144, 720}, /* apcie0 GICv2m MSI vector 8 */
    {145, 721}, /* apcie0 GICv2m MSI vector 9 */
    {146, 722}, /* apcie0 GICv2m MSI vector 10 */
    {147, 723}, /* apcie0 GICv2m MSI vector 11 */
    {148, 724}, /* apcie0 GICv2m MSI vector 12 */
    {149, 725}, /* apcie0 GICv2m MSI vector 13 */
    {150, 726}, /* apcie0 GICv2m MSI vector 14 */
    {151, 727}, /* apcie0 GICv2m MSI vector 15 */
};

/*
 * T8152 (M6) canonical AIC3 alias table.
 * Bit-identical to T8152FamilyPkg/AcpiTables/CSRT.aslc and
 * Glass/drivers/AppleAic/aic3_platform.c for all 16 aliases >= 1020, plus the
 * < 1020 identity ownership entries (SPMI, G18G GPU mailboxes, DCP mailbox).
 */
static const struct hv_aic_alias hv_aic_aliases_t8152[] = {
    {995, 1692}, /* usb-drd1: left-front Type-C xHCI */
    {996, 1349}, /* ans: internal NVMe storage */
    {997, 1834}, /* usb-drd3: right Type-C xHCI */
    {994, 1500}, /* mtp: SCM-over-RTKit mailbox recv-not-empty */
    {998, 1501}, /* mtp: SCM-over-RTKit mailbox recv-empty */
    {993, 1397}, /* uart0: serial console */
    {989, 1679}, /* dart-usb1: USB1 DART fault */
    {988, 1821}, /* dart-usb3: USB3 DART fault */
    {987, 1712}, /* acio1: USB4 NHI TX ring 0 */
    {986, 1700}, /* acio1: USB4 NHI RX ring 0 */
    {985, 1727}, /* dart-acio1: ACIO1 DART fault */
    {984, 1681}, /* dart-apciec1: TBT PCIe1 DART fault */
    {983, 1854}, /* acio3: USB4 NHI TX ring 0 */
    {982, 1842}, /* acio3: USB4 NHI RX ring 0 */
    {981, 1869}, /* dart-acio3: ACIO3 DART fault */
    {980, 1823}, /* dart-apciec3: TBT PCIe3 DART fault */
    {682, 682},  /* nub-spmi-a0: ACE3 SPMI bus 0 (< 1020 identity) */
    {684, 684},  /* nub-spmi-a1: ACE3 SPMI bus 1 (< 1020 identity) */
    {260, 260},  /* gfx-asc: G18G post-office mailbox #1 recv-not-empty */
    {261, 261},  /* gfx1-asc: G18G post-office mailbox #2 recv-not-empty */
    {264, 264},  /* dcp: display post-office mailbox #5 recv-not-empty */
};

/*
 * T8122 / J613 (MacBook Air 13-inch, M3, AIC3, 1600 IRQs, m1n1 timer SWIRQs at
 * [1552, 1600)).
 *
 * The >= 1020 entries are bit-identical to ntasi_aic3_t8122_aliases() in
 * Glass/drivers/AppleAic/aic3_platform.c and Mu J613BoardPkg/AcpiTables/CSRT.aslc.
 * J514s's published numbers are real device lines on J613, so do not reuse them.
 */
static const struct hv_aic_alias hv_aic_aliases_t8122[] = {
    {983, 1030}, /* usb-drd1: Type-C port 1 xHCI host */
    {982, 1034}, /* dart-usb1: USB1 DART fault */
    /* Identity-mapped < 1020 peripherals owned by Windows */
    {972, 972}, /* usb-drd0: Type-C port 0 xHCI host (< 1020 identity) */
    {976, 976}, /* dart-usb0: USB0 DART fault (< 1020 identity) */
    {742, 742}, /* ans: internal NVMe storage (< 1020 identity) */
    {757, 757}, /* uart0: serial console COM0 (< 1020 identity) */
    {824, 824}, /* dockchannel-mtp: keyboard + trackpad (< 1020 identity) */
    {822, 822}, /* dart-mtp: MTP DART fault (< 1020 identity) */
};

/*
 * T6030 / J514s (MacBook Pro 14-inch, M3 Pro, AIC3, 1920 IRQs, m1n1 timer
 * SWIRQs at [1792, 1920)).
 *
 * Bit-identical to ntasi_aic3_t6030_aliases() in Glass/drivers/AppleAic/aic3_platform.c
 * and Mu T6030FamilyPkg/AcpiTables/CSRT.aslc for all physical lines >= 1024,
 * plus identity entries for < 1020 devices owned by Windows.
 */
static const struct hv_aic_alias hv_aic_aliases_t6030[] = {
    {997, 1087}, /* usb-drd0: Type-C port 0 xHCI host */
    {995, 1145}, /* usb-drd1: Type-C port 1 xHCI host */
    {994, 1203}, /* usb-drd2: Type-C port 2 xHCI host */
    {990, 1091}, /* dart-usb0: USB0 DART fault */
    {989, 1149}, /* dart-usb1: USB1 DART fault */
    {988, 1207}, /* dart-usb2: USB2 DART fault */
    /* USB4 / ACIO / TBT PCIe (all 21 physical lines >= 1024; 971/972 skipped for apr) */
    {987, 1131}, /* acio-cpu0: ACIO0 RTKit mailbox recv-not-empty */
    {986, 1130}, /* acio-cpu0: ACIO0 RTKit mailbox recv-empty */
    {985, 1111}, /* acio0: USB4/TBT NHI RX ring 0 */
    {984, 1099}, /* acio0: USB4/TBT NHI TX ring 0 */
    {983, 1126}, /* dart-acio0: ACIO0 DART fault */
    {982, 1076}, /* apciec0: TBT PCIe0 port 0 link/controller */
    {981, 1077}, /* dart-apciec0: TBT PCIe0 DART fault */
    {980, 1189}, /* acio-cpu1: ACIO1 RTKit mailbox recv-not-empty */
    {979, 1188}, /* acio-cpu1: ACIO1 RTKit mailbox recv-empty */
    {978, 1169}, /* acio1: USB4/TBT NHI RX ring 0 */
    {977, 1157}, /* acio1: USB4/TBT NHI TX ring 0 */
    {976, 1184}, /* dart-acio1: ACIO1 DART fault */
    {975, 1134}, /* apciec1: TBT PCIe1 port 0 link/controller */
    {974, 1135}, /* dart-apciec1: TBT PCIe1 DART fault */
    {973, 1247}, /* acio-cpu2: ACIO2 RTKit mailbox recv-not-empty */
    {970, 1246}, /* acio-cpu2: ACIO2 RTKit mailbox recv-empty */
    {969, 1227}, /* acio2: USB4/TBT NHI RX ring 0 */
    {968, 1215}, /* acio2: USB4/TBT NHI TX ring 0 */
    {967, 1242}, /* dart-acio2: ACIO2 DART fault */
    {966, 1192}, /* apciec2: TBT PCIe2 port 0 link/controller */
    {965, 1193}, /* dart-apciec2: TBT PCIe2 DART fault */
    /* Identity-mapped < 1020 peripherals owned by Windows */
    {851, 851},  /* ans: internal NVMe storage (< 1020 identity) */
    {866, 866},  /* uart0: serial console COM0 (< 1020 identity) */
    {939, 939},  /* dockchannel-mtp: keyboard + trackpad (< 1020 identity) */
    {937, 937},  /* dart-mtp: MTP DART fault (< 1020 identity) */
    {509, 509},  /* nub-spmi-a0: Type-C ACE3 HPM0/HPM1 (< 1020 identity) */
    {511, 511},  /* nub-spmi-a1: Type-C ACE3 HPM2 (< 1020 identity) */
    {592, 592},  /* dcp: display coprocessor ASC recv-not-empty (< 1020 identity) */
    {835, 835},  /* gfx-asc: G15S GPU ASC recv-not-empty (< 1020 identity) */
    {888, 888},  /* admac-sio: MCA0 audio DMA (< 1020 identity) */
    {881, 881},  /* mca0: speaker audio cluster 0 (< 1020 identity) */
    {883, 883},  /* mca2: headset jack audio cluster 2 (< 1020 identity) */
    {891, 891},  /* i2c2: CS42L84 headset jack codec (< 1020 identity) */
    {901, 901},  /* dart-sio: SIO DART fault (< 1020 identity) */
    {359, 359},  /* isp: ISP15 FaceTime camera IPC mailbox (< 1020 identity) */
    {364, 364},  /* dart-isp: ISP DART fault (< 1020 identity) */
    {576, 576},  /* ane: H15 Neural Engine IRQ (< 1020 identity) */
    {577, 577},  /* dart-ane: ANE DART fault (< 1020 identity) */
    /*
     * apcie GICv2m PCIe MSI vectors (BCM4388 Wi-Fi/BT + GL9755 SDXC under FEAT_NV2 GICv3).
     * Live J514s ADT uses 135/137/139/141 for error-handler; [142..235] is completely free.
     * SPIs 144..159 are < 256 (PORT_T602X_MSIMAP) and map to apcie msi-vector-offset 1342..1357.
     */
    {144, 1342}, /* apcie MSI vector 0 */
    {145, 1343}, /* apcie MSI vector 1 */
    {146, 1344}, /* apcie MSI vector 2 */
    {147, 1345}, /* apcie MSI vector 3 */
    {148, 1346}, /* apcie MSI vector 4 */
    {149, 1347}, /* apcie MSI vector 5 */
    {150, 1348}, /* apcie MSI vector 6 */
    {151, 1349}, /* apcie MSI vector 7 */
    {152, 1350}, /* apcie MSI vector 8 */
    {153, 1351}, /* apcie MSI vector 9 */
    {154, 1352}, /* apcie MSI vector 10 */
    {155, 1353}, /* apcie MSI vector 11 */
    {156, 1354}, /* apcie MSI vector 12 */
    {157, 1355}, /* apcie MSI vector 13 */
    {158, 1356}, /* apcie MSI vector 14 */
    {159, 1357}, /* apcie MSI vector 15 */
};

/*
 * J714s (T6050) AIC3 aliases for lines above the Windows ARM64 PnP arbiter's
 * [32, 1024) ceiling, plus < 1024 identity entries granting ownership in
 * hv_aic_alias_is_owned(). All published GSIVs verified against the live
 * J714s ADT.
 */
static const struct hv_aic_alias hv_aic_aliases_t6050[] = {
    {996, 2338}, /* ans: internal NVMe storage (interrupts[4]) */
    {997, 1419}, /* usb-drd0: xHCI host (interrupts[0]) */
    {998, 1451}, /* usb-drd1: xHCI host (interrupts[0]) */
    {999, 1483}, /* usb-drd2: xHCI host (interrupts[0]) */
    {660, 660},  /* dockchannel-mtp: keyboard + trackpad */
    {513, 513},  /* isp0: primary IPC mailbox */
    {531, 531},  /* dart-isp0: ISP DART fault */
    {954, 954},  /* ane0: primary IRQ */
    {967, 967},  /* ane0: secondary IRQ */
    {955, 955},  /* dart-ane0: ANE DART fault */
    {579, 579},  /* aop: mailbox */
    {616, 616},  /* dart-aop: AOP DART fault */
    {397, 397},  /* pmp0: mailbox */
    {761, 761},  /* nub-spmi-a0: Ace3 SPMI bus 0 (hpm0, hpm1, hpm5 MagSafe) */
    {763, 763},  /* nub-spmi-a1: Ace3 SPMI bus 1 (hpm2) */
    /* USB4 / ACIO / TBT PCIe (Port 1 & Port 2; all published GSIVs verified free in live J714s ADT) */
    {850, 850},  /* acio-cpu1: ACIO1 RTKit mailbox recv-not-empty (< 1020 identity) */
    {849, 849},  /* acio-cpu1: ACIO1 RTKit mailbox recv-empty (< 1020 identity) */
    {991, 1623}, /* acio1: USB4/TBT NHI RX ring 0 */
    {992, 1611}, /* acio1: USB4/TBT NHI TX ring 0 */
    {993, 1638}, /* dart-acio1: ACIO1 DART fault */
    {994, 1437}, /* apciec1: TBT PCIe1 port 0 link/controller */
    {995, 1438}, /* dart-apciec1: TBT PCIe1 DART fault */
    {976, 1624}, /* acio1: USB4/TBT NHI RX ring 1 */
    {977, 1612}, /* acio1: USB4/TBT NHI TX ring 1 */
    {860, 860},  /* acio-cpu2: ACIO2 RTKit mailbox recv-not-empty (< 1020 identity) */
    {859, 859},  /* acio-cpu2: ACIO2 RTKit mailbox recv-empty (< 1020 identity) */
    {970, 1655}, /* acio2: USB4/TBT NHI RX ring 0 */
    {971, 1643}, /* acio2: USB4/TBT NHI TX ring 0 */
    {972, 1670}, /* dart-acio2: ACIO2 DART fault */
    {973, 1469}, /* apciec2: TBT PCIe2 port 0 link/controller */
    {974, 1470}, /* dart-apciec2: TBT PCIe2 DART fault */
    {978, 1656}, /* acio2: USB4/TBT NHI RX ring 1 */
    {979, 1644}, /* acio2: USB4/TBT NHI TX ring 1 */
    /* Unified GPU + internal DCP ASCWrap v6 mailbox recv-not-empty IRQs */
    {968, 2800}, /* gfx-asc: primary GPU ASCWrap v6 mailbox recv-not-empty */
    {969, 2804}, /* gfx1-asc: secondary GPU ASCWrap v6 mailbox recv-not-empty */
    {975, 1046}, /* dcp: internal DCP ASCWrap v6 mailbox recv-not-empty */
    /* DART fault IRQs + Port 0 USB4 / ACIO / TBT PCIe (verified free [1001..1011] in live J714s ADT) */
    {1001, 1423}, /* dart-usb0: USB0 DART fault */
    {1002, 1455}, /* dart-usb1: USB1 DART fault */
    {1003, 1487}, /* dart-usb2: USB2 DART fault */
    {1004, 2343}, /* dart-auss0: AUSS0 DART fault */
    {840, 840},   /* acio-cpu0: ACIO0 RTKit mailbox recv-not-empty (< 1020 identity) */
    {839, 839},   /* acio-cpu0: ACIO0 RTKit mailbox recv-empty (< 1020 identity) */
    {1005, 1591}, /* acio0: USB4/TBT NHI RX ring 0 */
    {1006, 1579}, /* acio0: USB4/TBT NHI TX ring 0 */
    {1007, 1606}, /* dart-acio0: ACIO0 DART fault */
    {1008, 1405}, /* apciec0: TBT PCIe0 port 0 link/controller */
    {1009, 1406}, /* dart-apciec0: TBT PCIe0 DART fault */
    {1010, 1592}, /* acio0: USB4/TBT NHI RX ring 1 */
    {1011, 1580}, /* acio0: USB4/TBT NHI TX ring 1 */
    /* External DisplayPort audio (admac-dispext0..3; verified free [1015..1018] in live J714s ADT) */
    {1015, 1092}, /* admac-dispext0 */
    {1016, 1164}, /* admac-dispext1 */
    {1017, 1236}, /* admac-dispext2 */
    {1018, 1308}, /* admac-dispext3 */
    /*
     * apcie0 GICv2m PCIe MSI vectors (N1 Wi-Fi/BT + GL9755 SDXC + apciec0..2 under FEAT_NV2 GICv3).
     * Live J714s 27.2 ADT walk confirms [205..255] has zero AIC3 hardware lines
     * (stockholm-spmi 224..230 belong to aop-spmi0, not aic); 208..239 is 16-aligned,
     * strictly < 256 (PORT_MSIMAP), disjoint from SDXC _PRT 148..151 and TBT1 _PRT 162..165,
     * and maps 1:1 to all 32 apcie0 port 0 MSI vectors (AIC3 1824..1855).
     */
    {208, 1824}, /* apcie0 MSI vector 0 */
    {209, 1825}, /* apcie0 MSI vector 1 */
    {210, 1826}, /* apcie0 MSI vector 2 */
    {211, 1827}, /* apcie0 MSI vector 3 */
    {212, 1828}, /* apcie0 MSI vector 4 */
    {213, 1829}, /* apcie0 MSI vector 5 */
    {214, 1830}, /* apcie0 MSI vector 6 */
    {215, 1831}, /* apcie0 MSI vector 7 */
    {216, 1832}, /* apcie0 MSI vector 8 */
    {217, 1833}, /* apcie0 MSI vector 9 */
    {218, 1834}, /* apcie0 MSI vector 10 */
    {219, 1835}, /* apcie0 MSI vector 11 */
    {220, 1836}, /* apcie0 MSI vector 12 */
    {221, 1837}, /* apcie0 MSI vector 13 */
    {222, 1838}, /* apcie0 MSI vector 14 */
    {223, 1839}, /* apcie0 MSI vector 15 */
    {224, 1840}, /* apcie0 MSI vector 16 */
    {225, 1841}, /* apcie0 MSI vector 17 */
    {226, 1842}, /* apcie0 MSI vector 18 */
    {227, 1843}, /* apcie0 MSI vector 19 */
    {228, 1844}, /* apcie0 MSI vector 20 */
    {229, 1845}, /* apcie0 MSI vector 21 */
    {230, 1846}, /* apcie0 MSI vector 22 */
    {231, 1847}, /* apcie0 MSI vector 23 */
    {232, 1848}, /* apcie0 MSI vector 24 */
    {233, 1849}, /* apcie0 MSI vector 25 */
    {234, 1850}, /* apcie0 MSI vector 26 */
    {235, 1851}, /* apcie0 MSI vector 27 */
    {236, 1852}, /* apcie0 MSI vector 28 */
    {237, 1853}, /* apcie0 MSI vector 29 */
    {238, 1854}, /* apcie0 MSI vector 30 */
    {239, 1855}, /* apcie0 MSI vector 31 */
};

/*
 * T8132 (Apple M4: J713, J773g, J604, J715, J623, J624 — AIC3).
 *
 * All 32 aliased lines (physical >= 1024) are bit-identical to Mu's
 * T8132FamilyPkg/AcpiTables/CSRT.aslc ALI2 tail and Glass's
 * drivers/AppleAic/aic3_platform.c t8132_aliases[], plus 16 apcie GICv2m PCIe
 * MSI aliases (160..175 -> 1506..1521, < 256 for PORT_T602X_MSIMAP) and 14
 * < 1020 identity ownership entries. All published GSIVs are union-free across
 * live 27.2 J713 and J773g ADTs.
 */
static const struct hv_aic_alias hv_aic_aliases_t8132[] = {
    {980, 1046}, /* uart0: serial console */
    {981, 1093}, /* dockchannel-mtp: keyboard + trackpad */
    {982, 1091}, /* dart-mtp: MTP DART fault */
    {983, 1279}, /* usb-drd0: Type-C port 0 xHCI host */
    {984, 1341}, /* usb-drd1: Type-C port 1 xHCI host */
    {985, 1403}, /* usb-drd2: Type-C port 2 xHCI host (J773g/J604/J624) */
    {986, 1465}, /* usb-drd3: Type-C port 3 xHCI host (J773g/J624) */
    {987, 1283}, /* dart-usb0: USB0 DART fault */
    {988, 1345}, /* dart-usb1: USB1 DART fault */
    {989, 1407}, /* dart-usb2: USB2 DART fault */
    {991, 1469}, /* dart-usb3: USB3 DART fault */
    {971, 1317}, /* acio-cpu0: ACIO0 RTKit recv-not-empty */
    {972, 1316}, /* acio-cpu0: ACIO0 RTKit recv-empty */
    {973, 1287}, /* acio0: USB4/TBT NHI TX ring 0 */
    {974, 1299}, /* acio0: USB4/TBT NHI RX ring 0 */
    {968, 1314}, /* dart-acio0: ACIO0 DART fault */
    {969, 1267}, /* apciec0: TBT PCIe0 port 0 link/controller */
    {960, 1268}, /* dart-apciec0: TBT PCIe0 DART fault */
    {961, 1379}, /* acio-cpu1: ACIO1 RTKit recv-not-empty */
    {962, 1378}, /* acio-cpu1: ACIO1 RTKit recv-empty */
    {956, 1349}, /* acio1: USB4/TBT NHI TX ring 0 */
    {957, 1361}, /* acio1: USB4/TBT NHI RX ring 0 */
    {958, 1376}, /* dart-acio1: ACIO1 DART fault */
    {959, 1329}, /* apciec1: TBT PCIe1 port 0 link/controller */
    {950, 1330}, /* dart-apciec1: TBT PCIe1 DART fault */
    {951, 1503}, /* acio-cpu3: ACIO3 RTKit recv-not-empty (J773g) */
    {952, 1502}, /* acio-cpu3: ACIO3 RTKit recv-empty (J773g) */
    {953, 1473}, /* acio3: USB4/TBT NHI TX ring 0 (J773g) */
    {954, 1485}, /* acio3: USB4/TBT NHI RX ring 0 (J773g) */
    {946, 1500}, /* dart-acio3: ACIO3 DART fault (J773g) */
    {947, 1453}, /* apciec3: TBT PCIe3 port 0 link/controller (J773g) */
    {944, 1454}, /* dart-apciec3: TBT PCIe3 DART fault (J773g) */
    /* apcie GICv2m PCIe MSI vectors (160..175 -> 1506..1521, < 256 for PORT_T602X_MSIMAP) */
    {160, 1506}, /* apcie MSI vector 0 */
    {161, 1507}, /* apcie MSI vector 1 */
    {162, 1508}, /* apcie MSI vector 2 */
    {163, 1509}, /* apcie MSI vector 3 */
    {164, 1510}, /* apcie MSI vector 4 */
    {165, 1511}, /* apcie MSI vector 5 */
    {166, 1512}, /* apcie MSI vector 6 */
    {167, 1513}, /* apcie MSI vector 7 */
    {168, 1514}, /* apcie MSI vector 8 */
    {169, 1515}, /* apcie MSI vector 9 */
    {170, 1516}, /* apcie MSI vector 10 */
    {171, 1517}, /* apcie MSI vector 11 */
    {172, 1518}, /* apcie MSI vector 12 */
    {173, 1519}, /* apcie MSI vector 13 */
    {174, 1520}, /* apcie MSI vector 14 */
    {175, 1521}, /* apcie MSI vector 15 */
    /* Identity-mapped < 1020 peripherals owned by Windows */
    {1018, 1018}, /* ans: internal NVMe storage (< 1020 identity) */
    {654, 654},   /* dcp: display coprocessor ASC recv-not-empty (< 1020 identity) */
    {994, 994},   /* gfx-asc: G16G GPU ASC recv-not-empty (< 1020 identity) */
    {562, 562},   /* smc: SMC mailbox (< 1020 identity) */
    {434, 434},   /* aop: AOP mailbox (< 1020 identity) */
    {457, 457},   /* dart-aop: AOP DART fault (< 1020 identity) */
    {878, 878},   /* pmp: PMP mailbox (< 1020 identity) */
    {369, 369},   /* isp: ISP mailbox (< 1020 identity) */
    {387, 387},   /* dart-isp: ISP DART fault (< 1020 identity) */
    {629, 629},   /* ane: ANE primary IRQ (< 1020 identity) */
    {642, 642},   /* ane: ANE secondary IRQ (< 1020 identity) */
    {630, 630},   /* dart-ane: ANE DART fault (< 1020 identity) */
    {520, 520},   /* nub-spmi-a0: ACE3 SPMI bus 0 (< 1020 identity) */
    {522, 522},   /* nub-spmi-a1: ACE3 SPMI bus 1 (< 1020 identity) */
};

/*
 * T6040 / T6041 (Apple M4 Pro / M4 Max: J614s, J616s, J773s, J614c, J616c, J575c — AIC3).
 *
 * All 27 aliased lines (physical >= 1024) are bit-identical to Mu's
 * T6040FamilyPkg/AcpiTables/CSRT.aslc ALI2 tail and Glass's
 * drivers/AppleAic/aic3_platform.c t6040_aliases[], plus 16 apcie0 GICv2m PCIe
 * MSI aliases (144..159 -> 2071..2086, < 256 for PORT_T602X_MSIMAP) and 16
 * < 1020 identity ownership entries. Lines 996..999 belong to /arm-io/smc and
 * are never aliased. All published GSIVs are union-free across live 26.6.2
 * J616s and J616c ADTs.
 */
static const struct hv_aic_alias hv_aic_aliases_t6040[] = {
    {995, 2583}, /* ans: internal NVMe storage (interrupts[4]) */
    {994, 1619}, /* usb-drd0: Type-C port 0 xHCI host */
    {993, 1651}, /* usb-drd1: Type-C port 1 xHCI host */
    {992, 1683}, /* usb-drd2: Type-C port 2 xHCI host */
    {984, 1144}, /* dcp: display coprocessor ASC recv-not-empty */
    {983, 1502}, /* gfx-asc: G16S/G16C GPU ASC recv-not-empty */
    {982, 1559}, /* uart0: serial console */
    {981, 1623}, /* dart-usb0: USB0 DART fault */
    {980, 1655}, /* dart-usb1: USB1 DART fault */
    {979, 1687}, /* dart-usb2: USB2 DART fault */
    {978, 1054}, /* ane0: ANE primary IRQ */
    {977, 1055}, /* dart-ane0: ANE DART fault */
    {976, 1762}, /* acio0: USB4/TBT5 NHI TX ring 0 */
    {975, 1774}, /* acio0: USB4/TBT5 NHI RX ring 0 */
    {974, 1789}, /* dart-acio0: ACIO0 DART fault */
    {973, 1605}, /* apciec0: TBT PCIe0 port 0 link/controller */
    {972, 1606}, /* dart-apciec0: TBT PCIe0 DART fault */
    {967, 1810}, /* acio1: USB4/TBT5 NHI TX ring 0 */
    {966, 1822}, /* acio1: USB4/TBT5 NHI RX ring 0 */
    {965, 1837}, /* dart-acio1: ACIO1 DART fault */
    {964, 1637}, /* apciec1: TBT PCIe1 port 0 link/controller */
    {963, 1638}, /* dart-apciec1: TBT PCIe1 DART fault */
    {962, 1858}, /* acio2: USB4/TBT5 NHI TX ring 0 */
    {933, 1870}, /* acio2: USB4/TBT5 NHI RX ring 0 */
    {932, 1885}, /* dart-acio2: ACIO2 DART fault */
    {931, 1669}, /* apciec2: TBT PCIe2 port 0 link/controller */
    {930, 1670}, /* dart-apciec2: TBT PCIe2 DART fault */
    /* apcie0 GICv2m PCIe MSI vectors (144..159 -> 2071..2086, < 256 for PORT_T602X_MSIMAP) */
    {144, 2071}, /* apcie0 MSI vector 0 */
    {145, 2072}, /* apcie0 MSI vector 1 */
    {146, 2073}, /* apcie0 MSI vector 2 */
    {147, 2074}, /* apcie0 MSI vector 3 */
    {148, 2075}, /* apcie0 MSI vector 4 */
    {149, 2076}, /* apcie0 MSI vector 5 */
    {150, 2077}, /* apcie0 MSI vector 6 */
    {151, 2078}, /* apcie0 MSI vector 7 */
    {152, 2079}, /* apcie0 MSI vector 8 */
    {153, 2080}, /* apcie0 MSI vector 9 */
    {154, 2081}, /* apcie0 MSI vector 10 */
    {155, 2082}, /* apcie0 MSI vector 11 */
    {156, 2083}, /* apcie0 MSI vector 12 */
    {157, 2084}, /* apcie0 MSI vector 13 */
    {158, 2085}, /* apcie0 MSI vector 14 */
    {159, 2086}, /* apcie0 MSI vector 15 */
    /* Identity-mapped < 1020 peripherals owned by Windows */
    {776, 776}, /* dockchannel-mtp: keyboard + trackpad (< 1020 identity) */
    {775, 775}, /* dart-mtp: MTP DART fault (< 1020 identity) */
    {997, 997}, /* smc: SMC mailbox (< 1020 identity) */
    {711, 711}, /* aop: AOP mailbox (< 1020 identity) */
    {734, 734}, /* dart-aop: AOP DART fault (< 1020 identity) */
    {415, 415}, /* pmp: PMP mailbox (< 1020 identity) */
    {646, 646}, /* isp0: ISP0 mailbox (< 1020 identity) */
    {664, 664}, /* dart-isp0: ISP0 DART fault (< 1020 identity) */
    {866, 866}, /* nub-spmi-a0: ACE3 SPMI bus 0 (< 1020 identity) */
    {868, 868}, /* nub-spmi-a1: ACE3 SPMI bus 1 (< 1020 identity) */
    {935, 935}, /* acio-cpu0: ACIO0 RTKit mailbox recv-not-empty (< 1020 identity) */
    {934, 934}, /* acio-cpu0: ACIO0 RTKit mailbox recv-empty (< 1020 identity) */
    {945, 945}, /* acio-cpu1: ACIO1 RTKit mailbox recv-not-empty (< 1020 identity) */
    {944, 944}, /* acio-cpu1: ACIO1 RTKit mailbox recv-empty (< 1020 identity) */
    {955, 955}, /* acio-cpu2: ACIO2 RTKit mailbox recv-not-empty (< 1020 identity) */
    {954, 954}, /* acio-cpu2: ACIO2 RTKit mailbox recv-empty (< 1020 identity) */
};

/*
 * T6020 / T6021 (M2 Pro / M2 Max, AIC2): ALI2 alias table matching Mu
 * Silicon/Apple/T602XFamilyPkg/AcpiTables/CSRT.aslc.
 */
static const struct hv_aic_alias hv_aic_aliases_t6020[] = {
    {37, 1274}, /* xhc1: boot USB */
    {38, 1832}, /* ans: internal NVMe storage */
    {39, 1292}, /* xhc2: USB-C port */
    {40, 1218}, /* mca: admac-sio */
    {41, 1211}, /* mca: cluster 0 */
    {42, 1213}, /* mca: cluster 2 */
    {43, 1221}, /* mca: i2c2 */
    {45, 1231}, /* sio: dart-sio */
    {46, 1146}, /* agx: GPU ASC mailbox */
    {47, 1198}, /* uart0: debug UART COM0 */
};

static const struct hv_aic_alias *hv_aic_alias_table(u32 *count)
{
    /*
     * Runtime-gated, not compile-time: the same m1n1 binary is chainloaded
     * onto other targets, and an alias is only ever correct for the SoC whose
     * device tree it was read from.
     */
    if (chip_id == T8142) {
        *count = ARRAY_SIZE(hv_aic_aliases_t8142);
        return hv_aic_aliases_t8142;
    }
    if (chip_id == T6050 || chip_id == T6051) {
        *count = ARRAY_SIZE(hv_aic_aliases_t6050);
        return hv_aic_aliases_t6050;
    }
    if (chip_id == T6020 || chip_id == T6021) {
        *count = ARRAY_SIZE(hv_aic_aliases_t6020);
        return hv_aic_aliases_t6020;
    }
    if (chip_id == T8152) {
        *count = ARRAY_SIZE(hv_aic_aliases_t8152);
        return hv_aic_aliases_t8152;
    }

    if (chip_id == T6030) {
        *count = ARRAY_SIZE(hv_aic_aliases_t6030);
        return hv_aic_aliases_t6030;
    }

    if (chip_id == T8122) {
        *count = ARRAY_SIZE(hv_aic_aliases_t8122);
        return hv_aic_aliases_t8122;
    }

    if (chip_id == T8132) {
        *count = ARRAY_SIZE(hv_aic_aliases_t8132);
        return hv_aic_aliases_t8132;
    }

    if (chip_id == T6040 || chip_id == T6041) {
        *count = ARRAY_SIZE(hv_aic_aliases_t6040);
        return hv_aic_aliases_t6040;
    }

    if (chip_id == T6031 || chip_id == T6034) {
        *count = ARRAY_SIZE(hv_aic_aliases_t6031);
        return hv_aic_aliases_t6031;
    }

    if (chip_id == T8103 && hv_t8152_gic()) {
        *count = ARRAY_SIZE(hv_aic_aliases_t8103);
        return hv_aic_aliases_t8103;
    }

    *count = 0;
    return NULL;
}

u32 hv_aic_alias_to_physical(u32 published)
{
    u32 count;
    const struct hv_aic_alias *table = hv_aic_alias_table(&count);

    for (u32 i = 0; i < count; i++) {
        if (table[i].published == published)
            return table[i].physical;
    }

    return published;
}

bool hv_aic_alias_is_owned(u32 published)
{
    u32 count;
    const struct hv_aic_alias *table = hv_aic_alias_table(&count);

    for (u32 i = 0; i < count; i++) {
        if (table[i].published == published)
            return true;
    }

    return false;
}

u32 hv_aic_alias_to_published(u32 physical)
{
    u32 count;
    const struct hv_aic_alias *table = hv_aic_alias_table(&count);

    for (u32 i = 0; i < count; i++) {
        if (table[i].physical == physical)
            return table[i].published;
    }

    return physical;
}
