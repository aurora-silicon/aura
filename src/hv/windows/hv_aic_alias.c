/* SPDX-License-Identifier: MIT */

#include "hv_aic_alias.h"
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
    {997, 1511}, /* usb-drd0: left Type-C port, xHCI host */
    {998, 1126}, /* gfx-mbox: primary G17G GPU ASC recv-not-empty */
    {999, 1130}, /* gfx1-mbox: secondary G17G GPU ASC recv-not-empty */
    {779, 779},  /* dcp-mbox: display coprocessor ASC recv-not-empty */
    {425, 425},  /* isp: ISP17a IPC mailbox */
    {443, 443},  /* dart-isp0..2: ISP DART fault */
    {751, 751},  /* ane: H17 Neural Engine primary IRQ */
    {764, 764},  /* ane: H17 Neural Engine secondary IRQ */
    {752, 752},  /* dart-ane0..2: ANE DART fault */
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
    /*
     * T8152 (J804) publishes no aliases yet, on purpose: M2 and M3 describe no
     * device with a line at or above the 1020 GSIV ceiling, and an alias is
     * only added with the milestone that needs it, so no line is published
     * early.  Planned, from a walk of the J804 ADT (520 distinct `interrupts`
     * lines, 242 inside [32,1020); of 960..1019 only 1009, 1011, 1013 and
     * 1015..1017 are taken, so 980..999 is free):
     *
     *   M4  996 -> 1349  ans (NVMe), the line the J804 DTS uses
     *   M5  drd1 1692 and drd3 1834, numbers from the free 980..999 block
     *   M7  MTP 1500/1501
     *
     * Re-run the free-line walk on the live ADT before each run.  A published
     * number must also never be one of aura's reserved timer software lines at
     * aic->nr_irq - 2 * 24 .. aic->nr_irq - 1 (2352..2399 with 0x960).
     */
    if (chip_id == T8152) {
        *count = 0;
        return NULL;
    }

    if (chip_id == T6031 || chip_id == T6034) {
        *count = ARRAY_SIZE(hv_aic_aliases_t6031);
        return hv_aic_aliases_t6031;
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
