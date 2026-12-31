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
 * aura's heap ends below both.  With an MTP handoff it ends below the staging pages, and where
 * those reach past the framebuffer slot (T8142: 512 MiB up) the slot and the guest move above them;
 * the staging address is a constant of the chip, so this too is the same on every boot.
 */
#define HV_WINDOWS_HIB_GUEST_OFFSET (512UL << 20)
#define HV_WINDOWS_HIB_FB_SLOT      (32UL << 20)
#define HV_WINDOWS_HIB_ADT_CAP      (2UL << 20) /* fixed, so Mu's address is */
#define HV_WINDOWS_HIB_PAGE_SIZE    (1UL << 14)
#define HV_WINDOWS_HIB_ALIGN        (32UL << 20)

struct hv_hib_layout {
    u64 heap_limit; /* aura's heap, with its reserve, must end here or below */
    u64 fb_slot;
    u64 guest_base;
};

static inline struct hv_hib_layout hv_hib_layout(u64 dram_base, u64 stage, u64 stage_size)
{
    struct hv_hib_layout l;

    l.guest_base = dram_base + HV_WINDOWS_HIB_GUEST_OFFSET;
    l.fb_slot = l.guest_base - HV_WINDOWS_HIB_FB_SLOT;
    l.heap_limit = stage_size ? stage : l.fb_slot;
    if (stage_size && stage + stage_size > l.fb_slot) {
        l.guest_base = ALIGN_UP(stage + stage_size + HV_WINDOWS_HIB_FB_SLOT, HV_WINDOWS_HIB_ALIGN);
        l.fb_slot = l.guest_base - HV_WINDOWS_HIB_FB_SLOT;
    }
    return l;
}

/*
 * Overflow-safe, 16 KiB-aligned shadow framebuffer byte size matching hv_fb_init().
 * Returns ~(u64)0 on overflow so callers reject oversized/malformed dimensions.
 */
static inline u64 hv_hib_fb_size(u64 stride, u64 height)
{
    const u64 page_mask = HV_WINDOWS_HIB_PAGE_SIZE - 1;

    if (!stride || !height)
        return 0;
    if (stride > (~(u64)0 - page_mask) / height)
        return ~(u64)0;
    return (stride * height + page_mask) & ~page_mask;
}

#endif
