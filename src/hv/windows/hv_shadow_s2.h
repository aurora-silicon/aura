/* SPDX-License-Identifier: MIT */

#ifndef HV_SHADOW_S2_H
#define HV_SHADOW_S2_H

#include "types.h"

/*
 * Demand-faulted 4 KiB Shadow Stage-2 MMU for FEAT_NV2 nested virtualization.
 *
 * Composes L1's Stage-2 translation (VTTBR_EL2/VTCR_EL2 in the VNCR page,
 * L2_IPA -> L1_IPA) with Aura's L0 Stage-2 table (L1_IPA -> PA or L0 MMIO hook).
 *
 * L0-trapped devices (vGIC, UART, AIC transition hooks, zero page) are never
 * mapped into the shadow table; L2 accesses to them return HV_S2_EMULATE_L0 so
 * Aura services them directly using L1_IPA without bouncing to L1.
 */

enum hv_s2_fault_res {
    HV_S2_MAPPED = 0,     /* Shadow S2 populated; resume L2 */
    HV_S2_EMULATE_L0 = 1, /* L1 mapped an L0-trapped/hooked IPA; emulate in Aura */
    HV_S2_INJECT_L1 = 2,  /* Unmapped or denied in L1 Stage-2; inject fault to L1 */
    HV_S2_UNMAPPED_L0 = 3 /* L1 mapped an address unmapped in L0 Stage-2 */
};

void hv_shadow_s2_init(void);

/* Look up or allocate a shadow S2 root for L1's VTTBR/VTCR. */
void hv_shadow_s2_get(u64 l1_vttbr, u64 l1_vtcr, u64 *hw_vttbr_out, u64 *hw_vtcr_out);

/* Resolve an L2 Stage-2 data or instruction abort at l2_ipa. */
enum hv_s2_fault_res hv_shadow_s2_handle_fault(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa,
                                               bool is_write, bool is_exec, bool is_el0,
                                               u64 *l1_ipa_out, u32 *l1_fsc_out);

/* Shadow S2 TLB maintenance driven by trapped L1 TLBI instructions. */
void hv_shadow_s2_inv_ipa(u64 l1_vttbr, u64 l2_ipa);
void hv_shadow_s2_inv_ipa_range(u64 l1_vttbr, u64 base_ipa, u64 pages);
void hv_shadow_s2_inv_vm(u64 l1_vttbr);
void hv_shadow_s2_inv_all(void);

/* Look up the hardware VTTBR for an existing L1 VTTBR (for Stage-1 TLBI under VMID). */
bool hv_shadow_s2_lookup_hw_vttbr(u64 l1_vttbr, u64 *hw_vttbr_out);

/* Software L1 Stage-2 walk for L1 AT S12E1* / S12E0* emulation -> architectural PAR_EL1. */
u64 hv_shadow_s2_walk_for_at(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write);

/* Software L2 IPA -> L1 IPA -> PA translation (race-free against concurrent S2 flushes). */
bool hv_shadow_s2_translate_ipa(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write, u64 *pa_out);
bool hv_shadow_s2_translate_ipa_ex(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write,
                                   bool is_exec, bool is_el0, u64 *pa_out);

/* Diagnostic totals. */
void hv_shadow_s2_stats(u64 *used_pages, u64 *total_pages, u64 *flushes, u64 *active_roots);

/*
 * Decode an L1 stage-2 TLBI by IPA (op1=4, CRn=8/9) from its CRm/op2 and Xt.
 * IPAS2E1{,IS,OS} / IPAS2LE1{,IS,OS}: Xt[35:0] = IPA[47:12], one 4K page (the code invalidates
 * the whole L1 leaf that holds it). RIPAS2E1{,IS,OS} / RIPAS2LE1{,IS,OS}: Arm ARM range
 * encoding, ((NUM+1) << (5*SCALE+1)) granules of TG from BaseADDR << granule shift.
 * Returns false for every other CRm/op2.
 */
static inline bool hv_shadow_s2_decode_ipa_tlbi(unsigned crm, unsigned op2, u64 val, u64 *base,
                                                u64 *pages)
{
    bool range;
    if (crm == 0 && (op2 == 1 || op2 == 5))
        range = false;
    else if (crm == 0 && (op2 == 2 || op2 == 6))
        range = true;
    else if (crm == 4)
        range = (op2 == 2 || op2 == 3 || op2 == 6 || op2 == 7);
    else
        return false;

    if (!range) {
        *base = (val & ((1ULL << 36) - 1)) << 12;
        *pages = 1;
        return true;
    }
    u32 tg = (u32)((val >> 46) & 3);
    u32 scale = (u32)((val >> 44) & 3);
    u32 num = (u32)((val >> 39) & 0x1f);
    u32 shift = (tg == 2) ? 14 : (tg == 3) ? 16 : 12; /* TG=0 is reserved: treat as 4K */
    *base = (val & ((1ULL << 37) - 1)) << shift;
    *pages = (((u64)num + 1) << (5 * scale + 1)) << (shift - 12);
    return true;
}

#endif
