/* SPDX-License-Identifier: MIT */
/* Scenarios for src/rtkit.c's start against the scripted firmware in firmware.c. */
#include <stdio.h>

#include "fw.h"
#include "rtkit.h"
#include "stubs.h"

#undef printf

static struct asc_dev *asc = (struct asc_dev *)0x1;
static struct dart_dev *dart = (struct dart_dev *)0x2;
static struct iova_domain *iovad = (struct iova_domain *)0x3;

/* The system endpoints a DCP announces: crashlog, syslog, debug, ioreport, oslog. */
#define DCP_EPMAP (BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(4) | BIT(8))

static void report(const char *what, bool ok)
{
    printf("%s=%d us=%lu sent=%u\n", what, ok, (unsigned long)fw_now_us(), fw.n_sent);
    for (unsigned i = 0; i < fw.n_sent; i++)
        printf("  ep%02x %016lx\n", fw.sent[i].ep, (unsigned long)fw.sent[i].msg);
    printf("log:\n%s\n", fw.log);
}

static bool start(const char *how, u32 mode)
{
    fw_reset();
    fw.mode = mode;
    fw.epmap = DCP_EPMAP;
    rtkit_dev_t *rtk = rtkit_init("dcp", asc, dart, iovad, NULL, false);
    bool ok;
    if (!strcmp(how, "boot"))
        ok = rtkit_boot(rtk);
    else if (!strcmp(how, "bounded"))
        ok = rtkit_boot_bounded(rtk);
    else
        ok = rtkit_boot_timed(rtk, 2000000);
    report(how, ok);
    if (ok && (mode & FW_OSLOG_COUNTER)) {
        /* Take the AP to quiesced as a hand-off does, with the counter outstanding. */
        struct rtkit_message m;
        while (rtkit_recv(rtk, &m) > 0)
            ;
        bool q = rtkit_quiesce(rtk);
        report("quiesce", q);
        return q;
    }
    return ok;
}

int main(int argc, char **argv)
{
    if (argc != 3)
        return 2;
    u32 mode = (u32)strtoul(argv[2], NULL, 0);
    return start(argv[1], mode) ? 0 : 1;
}
