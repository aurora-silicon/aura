/* SPDX-License-Identifier: MIT */

#ifndef HV_AIC_ALIAS_H
#define HV_AIC_ALIAS_H

#include "types.h"

/*
 * Published-GSIV <-> physical-AIC-line aliasing for the vGIC carrier.
 *
 * Windows' ARM64 PnP interrupt arbiter only accepts GSIVs inside the GIC
 * architectural SPI range.  Measured on J813 against the live arbiter:
 *
 *     type=2 lines=[32,1024) gsi=32 states=992
 *     IRQ GSIV 1277: unmapped
 *
 * so a device whose physical AIC line is >= 1020 cannot be published under its
 * real number.  A devnode that tries comes up
 * `state=DriversAdded problem=12` (CM_PROB_NO_VALID_LOG_CONFIG) and its driver
 * is never loaded.  Note 1020..1023 are architecturally special and
 * 1024..4095 are reserved, so no widening of the vGIC makes such a line legal
 * -- it has to be renumbered.
 *
 * On J414s that renumbering is done in firmware, by the "ALI2" tail of the
 * AIC2 CSRT, and applied by the Windows HAL extension after it takes over the
 * real AIC.  J813 has neither: its CSRT.aslc is an unbuilt stub, so
 * HalExtAppleInterruptController never loads and the guest stays on m1n1's
 * emulated GICv3 carrier for its whole life.  The boot log shows the carrier
 * coming up and never shows "Windows enabled AIC2 CONFIG".
 *
 * While the guest is on that carrier, m1n1 is the only thing that translates
 * between AIC lines and guest INTIDs -- it acks a physical AIC event and
 * injects the same number as a vINTID -- so m1n1 is where the renumbering
 * belongs.  This is deliberately the same shape as the firmware table
 * (published <-> physical, both directions) so the two cannot disagree about
 * direction if J813 ever grows a real CSRT.
 */

/* Guest INTID -> physical AIC line.  Identity when no alias covers it. */
u32 hv_aic_alias_to_physical(u32 published);

/* Physical AIC line -> guest INTID.  Identity when no alias covers it. */
u32 hv_aic_alias_to_published(u32 physical);

/*
 * Does this guest INTID name a physical AIC line m1n1 owns on the guest's
 * behalf?
 *
 * Only the aliased lines do.  Every other SPI the guest enables is a purely
 * virtual interrupt: the guest's GICv3 is a software carrier, and most of the
 * SPI space behind it has no device at all on this SoC.
 *
 * This distinction is load-bearing, not tidiness.  The translation helpers
 * above are identity on a miss, which is right for renumbering but wrong as an
 * ownership test: routing every guest GICD_ISENABLER straight to
 * aic_set_mask() unmasked a same-numbered *real* AIC line for every SPI
 * Windows enabled.  Measured on J813: lines belonging to other devices then
 * asserted into AIC target 0 with nothing to service them, CPU 6 took 117k
 * interrupts against ~8k on every other core, MTP interrupt delivery starved
 * to a stop, and the machine eventually wedged.  Ask this before touching
 * hardware on the guest's behalf.
 */
bool hv_aic_alias_is_owned(u32 published);

/*
 * Is this physical AIC line one of the aliased (owned) lines?  Unlike
 * hv_aic_alias_to_published(), a miss is a miss: the T8152 IRQ path pends a
 * hardware line only when this says yes, and masks every other line.
 */
bool hv_aic_alias_lookup_physical(u32 physical, u32 *published);

/*
 * T8152 D4: publish the USB aliases of the attached ports (bit 1 usb-drd1 -> 995,
 * bit 3 usb-drd3 -> 997); 0 withdraws them.  hv_usb.c only.
 */
void hv_aic_alias_t8152_usb(u32 port_mask);

/*
 * T8152 G0: the GPU ASC lines (gfx-asc, gfx1-asc ADT interrupts, in that order) published
 * under their own numbers while live; false withdraws them.  -1 (all four withdrawn) for a
 * line outside [32, 1020), a carrier virtual SPI, a USB line or a repeat.  Not called in G0.
 */
int hv_aic_alias_t8152_gpu(const u32 lines[4], bool live);

/*
 * T8152 ANE: publish the H18 Neural Engine primary IRQ line under its own number (< 1020)
 * while live; false withdraws it.
 */
int hv_aic_alias_t8152_ane(u32 line, bool live);

/*
 * T8152 unified 4-tier direct mode: publish the 16 canonical AIC3 aliases matching
 * Mu T8152FamilyPkg/AcpiTables/CSRT.aslc and Glass AppleAic/aic3_platform.c plus
 * the two < 1020 SPMI identity entries; false withdraws them (restoring carrier-only
 * dynamic slot ownership).
 */
void hv_aic_alias_t8152_unified(bool live);

#endif
