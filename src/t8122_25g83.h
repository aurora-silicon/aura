/* SPDX-License-Identifier: MIT */
#ifndef T8122_25G83_H
#define T8122_25G83_H

#include <stdbool.h>

#include "libfdt/libfdt.h"

/*
 * M3 MacBook Air (J613, J615) support for macOS 26.6.2 firmware. Firmware 27.2 on the same
 * machines uses none of it. To retire it, delete together:
 *  - this file and kboot_ext26.inc, with their callers in kboot.c;
 *  - the native branch of dt_t8122_dcpext_armed() in kboot.c;
 *  - t8122_gpu_publish_26() in kboot_gpu26.c;
 *  - dcp_soc_j613_25g83 and the code under fw25 and dcp25_*() in kboot_display_handoff.c;
 *  - the profile check for T8122 in dt_set_gpu() (kboot_gpu.c);
 *  - the V26_6_2 case for ISP_VER_T8122 in isp.c;
 *  - the rank 2 case of payload_profile_rank(). Keep refusing (rank 0) a tree with the profile
 *    as long as kernels ship one.
 * Other uses of V26_6_2 stay: M4 machines run that firmware too.
 */

/* J615 display and GPU handoffs require their own explicit switch. */
#define T8122_25G83_J615_OPT_IN "aurora,j615-25g83-experimental"

/* A J613, or a J615 with the opt-in. `dt` has /chosen set already. */
static inline bool t8122_25g83_board(const void *dt)
{
    bool j613 = !fdt_node_check_compatible(dt, 0, "apple,j613");
    bool j615 = !fdt_node_check_compatible(dt, 0, "apple,j615");
    if (j613 == j615)
        return false;
    if (j613)
        return true;
    int chosen = fdt_path_offset(dt, "/chosen"), len = 0;
    const char *optin = chosen < 0 ? NULL : fdt_getprop(dt, chosen, T8122_25G83_J615_OPT_IN, &len);
    return optin && len == 2 && optin[0] == '1' && !optin[1];
}

#endif
