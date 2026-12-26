/* SPDX-License-Identifier: MIT */

#ifndef HV_HIB_LAYOUT_H
#define HV_HIB_LAYOUT_H

/*
 * Where a Windows session that may hibernate (winhib=1) sits in RAM. The kernel that comes back
 * from the image goes on using the addresses of the boot that wrote it, so none of them may
 * depend on aura's heap or on the start of the RAM iBoot leaves to us, which both move from boot
 * to boot. Counted from the start of DRAM:
 *
 *   [fb_slot, +32 MiB)   the framebuffer the guest draws to
 *   [guest_base, ...)    guest RAM, 512 MiB up
 *
 * aura's heap ends below both.
 */
#define HV_WINDOWS_HIB_GUEST_OFFSET (512UL << 20)
#define HV_WINDOWS_HIB_FB_SLOT      (32UL << 20)
#define HV_WINDOWS_HIB_ADT_CAP      (2UL << 20) /* fixed, so Mu's address is */

struct hv_hib_layout {
    u64 fb_slot; /* aura's heap, with its reserve, must end here or below */
    u64 guest_base;
};

static inline struct hv_hib_layout hv_hib_layout(u64 dram_base)
{
    struct hv_hib_layout l;

    l.guest_base = dram_base + HV_WINDOWS_HIB_GUEST_OFFSET;
    l.fb_slot = l.guest_base - HV_WINDOWS_HIB_FB_SLOT;
    return l;
}

#endif
