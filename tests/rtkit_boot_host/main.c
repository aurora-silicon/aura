/* SPDX-License-Identifier: MIT */
/* Scenarios for src/rtkit.c's start against the scripted firmware in firmware.c. */
#include <stdio.h>
#include <sys/mman.h>

#include "fw.h"
#include "rtkit.h"
#include "smc.h"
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
/*
 * The crash message carries 42 address bits, so the log is mapped low: 256 MiB suits Linux
 * (below the x86-64 sanitizer shadow), 8 GiB macOS arm64 (above its 4 GiB page zero).
 */
static u8 *map_low(void)
{
    static const uintptr_t hints[] = {0x10000000UL, 0x200000000UL};

    for (unsigned i = 0; i < ARRAY_SIZE(hints); i++) {
        u8 *p = mmap((void *)hints[i], SZ_16K, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS,
                     -1, 0);
        if (p == MAP_FAILED)
            continue;
        if ((uintptr_t)p < (1UL << 42) && !((uintptr_t)p & (SZ_16K - 1)))
            return p;
        munmap(p, SZ_16K);
    }
    return NULL;
}

static bool warm(u32 mode)
{
    fw_reset();
    fw.mode = mode | FW_WARM;
    fw.epmap = BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(4);
    u8 *log = map_low();
    if (!log)
        return false;
    /* A log header, one message entry ("Cstr": 4 bytes of index, then the text), then the end. */
    u32 hdr[8] = {'CLHE', 0, SZ_16K, 0};
    u32 ent[4] = {'Cstr', 0, 0, 16 + 4 + 16};
    memcpy(log, hdr, sizeof(hdr));
    memcpy(log + 32, ent, sizeof(ent));
    memcpy(log + 32 + 16 + 4, "host test panic", 16);
    memcpy(log + 32 + 36, hdr, 4);
    fw.crashlog = (uintptr_t)log;
    fw.crashlog_size = SZ_16K;
    fw.sart_base = (uintptr_t)log + ((mode & FW_CRASHLOG_OUTSIDE_SART) ? SZ_16K : 0);
    fw.sart_size = SZ_16K;

    rtkit_dev_t *rtk = rtkit_init("nvme", asc, NULL, NULL, (sart_dev_t *)0x4, false);
    bool ok = rtkit_boot_warm(rtk, 0xffffffffu);
    report("warm", ok);
    printf("crashed_in_warm_start=%d\n", rtkit_crashed_in_warm_start(rtk));
    return ok;
}

/* The IOP put to idle for good, as before its power goes: how it ended, and its CPU after it. */
static bool idle_stop(u32 mode)
{
    struct rtkit_message m;

    fw_reset();
    fw.mode = mode | FW_OSLOG_REQUEST;
    fw.epmap = DCP_EPMAP;
    fw.cpu_running = true;
    rtkit_dev_t *rtk = rtkit_init("dcp", asc, dart, iovad, NULL, false);
    if (!rtkit_boot(rtk))
        return false;
    while (rtkit_recv(rtk, &m) > 0)
        ;
    u64 begin = fw_now_us();
    bool ok = rtkit_idle_served(rtk);
    report("idle_stop", ok);
    printf("running=%d idle=%d recv_off=%d took=%lu\n", fw.cpu_running, asc_cpu_idle(asc),
           fw.recv_off, (unsigned long)(fw_now_us() - begin));
    return ok;
}

/*
 * The idle at the end of a stage (aura#613): asked once, with a 1 s wait, then up to 10 s more
 * for the same IDLE (rtkit_idle_wait()) if the first wait missed it. waited_ms is the second wait.
 */
static bool idle(u32 mode)
{
    fw_reset();
    fw.mode = mode;
    fw.epmap = DCP_EPMAP;
    rtkit_dev_t *rtk = rtkit_init("nvme", asc, dart, iovad, NULL, false);
    if (!rtkit_boot_timed(rtk, 2000000)) {
        report("boot", false);
        return false;
    }
    struct rtkit_message m;
    while (rtkit_recv(rtk, &m) > 0)
        ;
    bool first = rtkit_idle_timed(rtk, 1000000);
    u64 start = fw_now_us();
    bool late = !first && rtkit_idle_wait(rtk, 10000000);
    printf("first=%d late=%d asks=%u cpu_running=%d waited_ms=%lu\n", first, late, fw.idle_asks,
           fw.cpu_running, (unsigned long)((fw_now_us() - start) / 1000));
    printf("log:\n%s\n", fw.log);
    return first || late;
}

/*
 * aura's SMC session for a Windows power-off, restart or N1 relink (aura#960): whatever state the
 * guest left the SMC in, a key write must arrive. wakes counts the handshakes that were tried.
 */
static bool smc(u32 mode)
{
    fw_reset();
    fw.epmap = BIT(0) | BIT(1) | BIT(2) | BIT(4);
    fw_smc_start(mode);
    smc_dev_t *smc = smc_init_adopt_timed(2000000);
    unsigned wakes = 0;
    for (unsigned i = 0; i < fw.n_sent; i++)
        wakes += fw.sent[i].ep == 0 && fw.sent[i].msg == 0x0060000000000220UL;
    u64 opened = fw_now_us();
    bool ok = smc && !smc_write_u32(smc, 'MBSE', 'offw');
    printf("smc=%d write=%d writes=%u key=%08x value=%08x wakes=%u open_ms=%lu\n", !!smc, ok,
           fw.smc_writes, fw.smc_key, fw.smc_value, wakes, (unsigned long)(opened / 1000));
    printf("log:\n%s\n", fw.log);
    smc_detach(smc);
    return ok;
}

int main(int argc, char **argv)
{
    if (argc != 3)
        return 2;
    u32 mode = (u32)strtoul(argv[2], NULL, 0);
    if (!strcmp(argv[1], "warm"))
        return warm(mode) ? 0 : 1;
    if (!strcmp(argv[1], "idle_stop"))
        return idle_stop(mode) ? 0 : 1;
    if (!strcmp(argv[1], "idle"))
        return idle(mode) ? 0 : 1;
    if (!strcmp(argv[1], "smc"))
        return smc(mode) ? 0 : 1;
    return start(argv[1], mode) ? 0 : 1;
}
