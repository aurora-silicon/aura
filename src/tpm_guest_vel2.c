/* SPDX-License-Identifier: MIT */

/*
 * The EL2 registers a guest at virtual EL2 writes by their EL2 names land, under FEAT_NV2, in
 * aura's trap handler (nv2.c), which puts them into the hardware EL1 registers that run the guest.
 * With the guest's HCR_EL2.E2H set (Apple cores are E2H RES1, and nv2.c starts every guest with
 * it), the EL2 layouts are the EL1 ones and the value goes through as is. A guest that clears E2H
 * in its HCR_EL2 view (the NV2 page, which aura cannot police) writes the non-VHE layouts; these
 * convert them. Pure functions, host-tested (tests/python/test_tpm_guest_host.py).
 */

#include "tpm_guest_vel2.h"

#define TCR_EL2_PS   (7UL << 16) /* non-VHE TCR_EL2: PS[18:16] */
#define TCR_EL2_TBI  (1UL << 20)
#define TCR_EL2_HA   (1UL << 21)
#define TCR_EL2_HD   (1UL << 22)
#define TCR_EL2_HPD  (1UL << 24)
#define TCR_LOW_KEEP 0xffffUL /* T0SZ, IRGN0, ORGN0, SH0, TG0: same place in both layouts */
#define TCR1_EPD1    (1UL << 23)
#define TCR1_TG1_4K  (2UL << 30)
#define TCR1_IPS_SH  32
#define TCR1_TBI0    (1UL << 37)
#define TCR1_HA      (1UL << 39)
#define TCR1_HD      (1UL << 40)
#define TCR1_HPD0    (1UL << 41)

/*
 * An IPS above the implemented PA size (ID_AA64MMFR0_EL1.PARange) is, architecturally, "as if the
 * implemented size" with software told not to rely on it. The J413 smoke (S1) turned the MMU on
 * with IPS 40 bits on a 36-bit part and took an address size fault at level 0 on a TTBR above 4
 * GiB: give the hardware the implemented size.
 */
static u64 tpmg_vel2_tcr_clamp_ips(u64 tcr, unsigned parange)
{
    u64 ips = (tcr >> TCR1_IPS_SH) & 7;
    if (ips > parange)
        tcr = (tcr & ~(7UL << TCR1_IPS_SH)) | ((u64)parange << TCR1_IPS_SH);
    return tcr;
}

u64 tpmg_vel2_tcr(u64 value, bool e2h, unsigned parange)
{
    if (e2h)
        return tpmg_vel2_tcr_clamp_ips(value, parange);
    /* One VA range, as the non-VHE EL2 regime has: TTBR1 walks off, a valid TG1. */
    u64 tcr = (value & TCR_LOW_KEEP) | TCR1_EPD1 | TCR1_TG1_4K;
    tcr |= ((value & TCR_EL2_PS) >> 16) << TCR1_IPS_SH;
    if (value & TCR_EL2_TBI)
        tcr |= TCR1_TBI0;
    if (value & TCR_EL2_HA)
        tcr |= TCR1_HA;
    if (value & TCR_EL2_HD)
        tcr |= TCR1_HD;
    if (value & TCR_EL2_HPD)
        tcr |= TCR1_HPD0;
    return tpmg_vel2_tcr_clamp_ips(tcr, parange);
}

#define CPTR_EL2_TFP   (1UL << 10)
#define CPTR_EL2_TZ    (1UL << 8)
#define CPTR_EL2_TSM   (1UL << 12)
#define CPTR_EL2_TCPAC (1UL << 31)
#define CPACR_FPEN_ALL (3UL << 20)
#define CPACR_ZEN_ALL  (3UL << 16)
#define CPACR_SMEN_ALL (3UL << 24)

u64 tpmg_vel2_cptr(u64 value, bool e2h)
{
    if (e2h)
        return value;
    /* Non-VHE CPTR_EL2 traps by setting bits; the VHE (CPACR) layout enables by setting them. */
    u64 cpacr = value & CPTR_EL2_TCPAC;
    if (!(value & CPTR_EL2_TFP))
        cpacr |= CPACR_FPEN_ALL;
    if (!(value & CPTR_EL2_TZ))
        cpacr |= CPACR_ZEN_ALL;
    if (!(value & CPTR_EL2_TSM))
        cpacr |= CPACR_SMEN_ALL;
    return cpacr;
}
