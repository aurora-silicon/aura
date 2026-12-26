/* SPDX-License-Identifier: MIT */
#ifndef PAYLOAD_PROFILE_H
#define PAYLOAD_PROFILE_H

#include "libfdt/libfdt.h"

/* Legacy trees are the default fallback (rank 1). Firmware-specific trees win
 * regardless of archive order when their OS firmware matches (rank 2) and are
 * never selected on other firmware (rank 0). The caller ranks only trees whose
 * root compatible is this Mac's, so the board is not checked again here:
 * - T8122 25G83 (os_26_6_2): apple,j613-25g83-profile + 26.6.2 compat.
 *   Selecting the tree hands nothing over by itself; t8122_25g83_board()
 *   (t8122_25g83.h) decides that for the display and the GPU, with the switch
 *   aura.conf supplies only after the device trees have been ranked.
 * - M2 laptop macOS 27+ (os_27): a separate tree marks the MTP helper
 *   apple,rtkit-keep-running. Other MTP blocks can carry the same marker
 *   in their only tree, which must remain usable on earlier firmware.
 */
static inline int payload_profile_rank(const void *dt, bool os_26_6_2)
{
    int dcp = fdt_path_offset(dt, "dcp"), len = 0;
    const fdt32_t *profile =
        dcp < 0 ? NULL : fdt_getprop(dt, dcp, "apple,j613-25g83-profile", &len);
    if (!profile)
        return 1;
    if (len != 4 || fdt32_ld(profile) != 1 || !os_26_6_2)
        return 0;
    const fdt32_t *compat = fdt_getprop(dt, dcp, "apple,firmware-compat", &len);
    return compat && len == 12 && fdt32_ld(compat) == 26 && fdt32_ld(compat + 1) == 6 &&
                   fdt32_ld(compat + 2) == 2
               ? 2
               : 0;
}

static inline int payload_profile_rank_fw(const void *dt, bool os_26_6_2, bool os_27)
{
    int mtp = fdt_node_offset_by_compatible(dt, -1, "apple,t8112-mtp");
    if (mtp == -FDT_ERR_NOTFOUND)
        mtp = fdt_node_offset_by_compatible(dt, -1, "apple,t6020-mtp");
    if (mtp >= 0 && fdt_getprop(dt, mtp, "apple,rtkit-keep-running", NULL))
        return os_27 ? 2 : 0;

    return payload_profile_rank(dt, os_26_6_2);
}
#endif
