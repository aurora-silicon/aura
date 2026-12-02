/* SPDX-License-Identifier: MIT */
/* Scenarios for src/rtkit.c's start against the scripted firmware in firmware.c. */
#include <stdio.h>
#include <sys/mman.h>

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

/*
 * ANS after a power cycle under kept state (T8132): a warm start through a SART, whose firmware
 * crashes after the endpoint map with its crash log in a buffer an earlier stage granted.
 */
#define CRASHLOG_VA 0x10000000UL

static bool warm(u32 mode)
{
    fw_reset();
    fw.mode = mode | FW_WARM;
    fw.epmap = BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(4);
    u8 *log = mmap((void *)CRASHLOG_VA, SZ_16K, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    if (log != (u8 *)CRASHLOG_VA)
        return false;
    /* A log header, one message entry ("Cstr": 4 bytes of index, then the text), then the end. */
    u32 hdr[8] = {'CLHE', 0, SZ_16K, 0};
    u32 ent[4] = {'Cstr', 0, 0, 16 + 4 + 16};
    memcpy(log, hdr, sizeof(hdr));
    memcpy(log + 32, ent, sizeof(ent));
    memcpy(log + 32 + 16 + 4, "host test panic", 16);
    memcpy(log + 32 + 36, hdr, 4);
    fw.crashlog = CRASHLOG_VA;
    fw.crashlog_size = SZ_16K;
    fw.sart_base = (mode & FW_CRASHLOG_OUTSIDE_SART) ? CRASHLOG_VA + SZ_16K : CRASHLOG_VA;
    fw.sart_size = SZ_16K;

    rtkit_dev_t *rtk = rtkit_init("nvme", asc, NULL, NULL, (sart_dev_t *)0x4, false);
    bool ok = rtkit_boot_warm(rtk, 0xffffffffu);
    report("warm", ok);
    printf("crashed_in_warm_start=%d\n", rtkit_crashed_in_warm_start(rtk));
    return ok;
}

int main(int argc, char **argv)
{
    if (argc != 3)
        return 2;
    u32 mode = (u32)strtoul(argv[2], NULL, 0);
    if (!strcmp(argv[1], "warm"))
        return warm(mode) ? 0 : 1;
    return start(argv[1], mode) ? 0 : 1;
}
