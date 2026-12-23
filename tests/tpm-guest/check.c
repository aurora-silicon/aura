/* SPDX-License-Identifier: MIT */
#include <string.h>

#include "tpm_guest_backend.h"
#include "tpm_guest_log.h"
#include "tpm_guest_vel2.h"

/* Test the actual guest objects without the Apple SoC startup path. */
int check_guest(u64 current_el)
{
    static const u8 startup[] = {0x80, 1, 0, 0, 0, 12, 0, 0, 1, 0x44, 0, 0};
    static const u8 failure[] = {0x80, 1, 0, 0, 0, 10, 0, 0, 1, 1};
    static const u8 digest[32] = {0x42};
    struct tpmg_log log;
    u8 buffer[256], locality = 0xff;

    if (current_el != 8)
        return 1;
    if (tpmg_vel2_tcr(0x200803519ULL, true, 1) != 0x100803519ULL)
        return 2;
    if (tpmg_log_init(&log, buffer, sizeof(buffer)) || log.pos != 65 ||
        memcmp(buffer + 32, "Spec ID Event03", 16))
        return 3;
    if (tpmg_log_event(&log, 1, TPMG_EV_PLATFORM_CONFIG_FLAGS, digest, "dt", 2) ||
        log.pos != 117 || memcmp(buffer + 65 + 14, digest, sizeof(digest)))
        return 4;
    if (tpmg_backend_init(digest, &locality) || locality != 0)
        return 5;

    tpmg_backend_tis_write(0, 1, 2); /* request locality 0 */
    if (!(tpmg_backend_tis_read(0, 1) & 0x20))
        return 6;
    tpmg_backend_tis_write(0x18, 1, 0x40); /* commandReady */
    for (unsigned i = 0; i < sizeof(startup); i++)
        tpmg_backend_tis_write(0x24, 1, startup[i]);
    tpmg_backend_tis_write(0x18, 1, 0x20); /* tpmGo */
    for (unsigned i = 0; i < sizeof(failure); i++) {
        if (!(tpmg_backend_tis_read(0x18, 1) & 0x10) ||
            tpmg_backend_tis_read(0x24, 1) != failure[i])
            return 7;
    }
    if (tpmg_backend_tis_read(0x18, 1) & 0x10)
        return 8;
    /* Require a success marker as well as a clean emulator exit. */
    const char *message = "EL2 guest checks passed\n";
    while (*message)
        *(volatile u32 *)0x09000000 = *message++; /* virt PL011 */
    return 0;
}
