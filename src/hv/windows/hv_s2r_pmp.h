/* SPDX-License-Identifier: MIT */
/*
 * The PMP across a sleep of the SoC under Windows.  Windows' own driver (Glass ApplePmp) starts
 * it and services it, but never learns that the SoC slept.  So aura, which finds the PMP's windows
 * in the ADT, stops one that runs before the commit and brings it back after the wake.
 *
 * Follows the Linux T8142 path (drivers/soc/apple/pmp.rs and pmp-export.c, rtkit.c's
 * apple_rtkit_sleep_idle_polled() and apple_rtkit_sleep_return(), sleep.c's
 * apple_sleep_coproc_run_off(); GPL-2.0-only OR MIT):
 *  - the stop is the commit's, after every refusal: the polled AP idle, then the IOP idle, the
 *    receive side off, RUN cleared twice (hv_s2r_ans.c does those steps; the PMP's CPU status
 *    does not read DOWN on T8142, so its 5 ms wait runs out and is only noted, as in Linux);
 *  - nothing is copied out of its SRAM (T8142's table has no SRAM backup);
 *  - the wake is a warm restart: the receive side on, RUN set, then the firmware's HELLO, its
 *    endpoint map echoed (bit 1 added to the parts before the last) with no
 *    endpoint started again, its IOP power acknowledgment, then AP power ON.  No IOP power
 *    INIT is sent: that is the cold boot's.  The firmware keeps its endpoints, and everything
 *    the host gave it; a repeated buffer request of the same size is answered with the same
 *    buffer and a changed one is refused (the caller's handler).
 * Linux stops the GPU first, so the PMP sees the GPU's requests withdrawn before it idles.  Under
 * Windows the GPU must be down for the query to clear at all (hv_soc_sleep.h).  Linux withdraws
 * every other device's request too (drivers/pmdomain/apple/pmp-report.c, apple_pmp_report_sleep()
 * and apple_pmp_report_wake()); Windows' driver leaves the ones it made standing (17).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  Before anything is armed, and again right before the SEP is told: each refuses
 *
 *  1. The caller has no PMP it could stop.  No sleep (NOT_OWNED).  The query says the same: it
 *     passes the PMP's power words only for one the commit will stop (hv_soc_sleep.h, 13).
 *  2. A PMP aura gave up after an earlier wake (lost) is already stopped: nothing to stop, and
 *     it does not hold the sleep back (GIVEN_UP, which counts as an OK).
 *  3. The PMP domain reads off under a session that runs: something else took it down.  Nothing
 *     is read behind it; no sleep (OFF).
 *  4. Its CPU's RUN bit is clear: the idle request would never be answered (NOT_RUNNING).
 *  5. A message waits, and nobody reads it: the guest's PMP driver stops its poll while the
 *     display is off, so refusing for it would refuse for the whole standby.  Both checks take
 *     and answer notifications as the stop does (hv_s2r_ans_drain()), and give the other system
 *     endpoints' messages to the caller's handler (14).  Anything of management's or of the
 *     guest driver's own endpoint, or no room to send: BUSY, and the caller's log says what
 *     came.
 *  6. A register read faults (FAULT).
 *  The check also keeps a signature of the PMP's DART stream registers and of the boot-argument
 *  record in its SRAM (16), from the first check of each try.
 *
 *  The stop: after the SEP is told, before the ANS; nothing calls it off
 *
 *  7. hv_s2r_ans.h 7-13, with the OSLOG counters echoed as Linux does on T8142.  The caller
 *     stops its own servicing first (no other core runs, and its tick is masked), so the polled
 *     stop is the only reader of the mailbox.
 *
 *  On the way back: one deadline (HV_S2R_PMP_WAKE_US), and a failure gives the PMP up for this
 *  boot (the camera is lost until the next one); it is never a failure of the sleep
 *
 *  8. Nothing was stopped this sleep: nothing is touched (NOT_STOPPED).
 *  9. The PMP domain reads off: nothing touched (OFF), given up.
 * 10. The DART's access filter (DAPF) is lost in a sleep, and the firmware's DMA would fault: it
 *     is programmed again first, as Linux's apple_dart_resume_noirq() does (DAPF).
 * 11. The DART's stream registers or the boot-argument record do not read as they did at the
 *     check: the tables or the record the firmware runs from are not the ones it had.  It is not
 *     started (DART, SRAM).  Reads only.
 * 12. The firmware does not come back: no HELLO, no map, no acknowledgment within the deadline
 *     (TIMEOUT), a HELLO with no version in common (HELLO), a crash report (CRASHED), no room
 *     to answer (ROOM, SEND), or a fault (FAULT).  The receive side is turned off and RUN
 *     cleared twice again, so a firmware half up raises nothing that nobody takes.
 * 13. An acknowledgment comes before what it answers (an IOP state before the map is done):
 *     kept, and AP power ON is sent once both are in, in Linux's order.
 * 14. Messages for other endpoints during the restart (syslog, IOReport, CoreAnalytics, OSLOG,
 *     the PMP's own) go to the caller's handler, which answers them as in the session.
 * 15. It works: the caller resumes its servicing (WOKE).
 * 16. The signatures are kept in this state, which the caller cleans to memory last.
 *
 *  The devices' requests, a word and the performance words after it in a table the PMP shares
 *
 * 17. The guest's driver leaves requests standing (the displays, the SSD, the GPU), and PMP
 *     firmware faults if a device domain (external displays, GPU) goes down while its request or
 *     DVFS floor is still asserted.  The withdrawal runs before those domains go down, drops active
 *     DVFS entries to level 0 first and clears the device request bits next (as Linux pmp-report.c
 *     and Windows ApplePmpReport.c do), and gives the PMP HV_S2R_PMP_ACK_DOWN_US to take that in.
 *     Bits that are not devices' are left alone.  If a later step refuses the sleep, the requests
 *     are put back before returning to the guest.
 * 18. The withdrawal is not acknowledged: noted, and the stop goes on (7: nothing calls it off).
 * 19. The table is lost in the sleep, or the guest finds its requests gone: the word goes back
 *     as it was, then the performance words that were valid, in Linux's order, after the restart.
 *     Also to a PMP that was given up, whose table the guest's drivers still read; not behind a
 *     domain that is off, and only what this sleep's stop took.
 * 20. No table in the ADT, or one that faults: the stop and the restart are as without it.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_PMP_H
#define HV_S2R_PMP_H

#include <stdbool.h>
#include <stdint.h>

#include "hv_s2r_ans.h"

#define HV_S2R_PMP_WAKE_US     1000000 /* one deadline for the whole restart */
#define HV_S2R_PMP_EP_CRASHLOG 1
#define HV_S2R_PMP_EP_APP      0x20 /* the first endpoint that is not RTKit's own */
#define HV_S2R_PMP_HELLO       0x1
#define HV_S2R_PMP_HELLO_ACK   0x2
#define HV_S2R_PMP_EPMAP       0x8 /* its reply has the same type */
#define HV_S2R_PMP_EPMAP_LAST  (1ULL << 51)
#define HV_S2R_PMP_EPMAP_MORE  (1ULL << 0)
#define HV_S2R_PMP_PWR_ON      0x20
#define HV_S2R_PMP_VERSION     12     /* the highest RTKit version Linux speaks */
#define HV_S2R_PMP_ACK_DOWN_US 50000  /* 17: Linux's */
#define HV_S2R_PMP_STATUS_US   50000  /* 19: wait for PMP-STATUS != 0 after warm restart */
#define HV_S2R_PMP_ACK_UP_US   100000 /* 19: only looked at, so shorter than Linux's second */
#define HV_S2R_PMP_PERF_MAX    16
#define HV_S2R_PMP_PERF_VALID  (1ULL << 61)

/* 17-20: the table's words by their entry; writes go through its own window */
struct hv_s2r_pmp_requests {
    uint64_t (*read)(void *ctx, uint32_t entry);
    void (*write)(void *ctx, uint32_t entry, uint64_t val);
    uint32_t request, ack;
    uint32_t perf, perf_n; /* at most HV_S2R_PMP_PERF_MAX */
    uint64_t devices;      /* the bits of the two words that are devices' */
    uint32_t status;       /* optional PTD entry for PMP-STATUS (0 if absent) */
    /* optional: bits of PS-REQ (and perf_skip_mask bits for SOC-DEV-DVFS) whose hardware
     * domains are currently powered off and must not be re-asserted until guest wake */
    uint64_t (*wake_off_devices)(void *ctx, uint32_t *perf_skip_mask);
};

struct hv_s2r_pmp_io {
    /* the PMP's CPU window and mailbox; powered() is the PMP domain; nvme_r32 is not used */
    const struct hv_s2r_ans_io *rtkit;
    uint64_t (*dart_sig)(void *ctx); /* 11: a signature of the DART stream's registers */
    uint64_t (*sram_sig)(void *ctx); /* 11: a signature of the boot-argument record */
    bool (*dapf_replay)(void *ctx);  /* 10 */
    /* 14: a message for any endpoint but management; returns false on a crash report */
    bool (*handle)(void *ctx, uint64_t msg, uint32_t ep);
    const struct hv_s2r_pmp_requests *requests; /* 20: NULL for none */
};

enum hv_s2r_pmp_check {
    HV_S2R_PMP_OK = 0,
    HV_S2R_PMP_GIVEN_UP,    /* 2: an OK */
    HV_S2R_PMP_NOT_OWNED,   /* 1 */
    HV_S2R_PMP_OFF,         /* 3 */
    HV_S2R_PMP_NOT_RUNNING, /* 4 */
    HV_S2R_PMP_BUSY,        /* 5 */
    HV_S2R_PMP_FAULT,       /* 6 */
};

enum hv_s2r_pmp_wake {
    HV_S2R_PMP_WOKE = 0,         /* 15 */
    HV_S2R_PMP_WAKE_NOT_STOPPED, /* 8 */
    HV_S2R_PMP_WAKE_OFF,         /* 9 */
    HV_S2R_PMP_WAKE_DAPF,        /* 10 */
    HV_S2R_PMP_WAKE_DART,        /* 11 */
    HV_S2R_PMP_WAKE_SRAM,        /* 11 */
    HV_S2R_PMP_WAKE_TIMEOUT,     /* 12 */
    HV_S2R_PMP_WAKE_HELLO,
    HV_S2R_PMP_WAKE_CRASHED,
    HV_S2R_PMP_WAKE_ROOM,
    HV_S2R_PMP_WAKE_SEND,
    HV_S2R_PMP_WAKE_FAULT,
};

/* Kept in the sleep's state (16), cleaned to memory last. */
struct hv_s2r_pmp {
    struct hv_s2r_ans rtkit; /* 7: the stop's state and report */
    bool given_up;           /* 2: the caller's, as the check saw it */
    bool sigs;               /* the signatures below are this try's */
    uint64_t dart_sig, sram_sig;
    uint32_t control; /* as the last check read it */
    /* the wake's report */
    enum hv_s2r_pmp_wake wake;
    bool hello, epmap_done, iop_acked, ap_sent;
    uint32_t version, epmap_parts;
    uint32_t iop_state, ap_state;
    uint32_t wake_us, seen, handled;
    /* 17-19 */
    bool withdrawn; /* the words below are to go back */
    bool restore_crashed;
    uint64_t request, restored_request, perf[HV_S2R_PMP_PERF_MAX];
    uint64_t status_wake;
    uint64_t ack_before, ack_down, ack_up; /* before the stop, after the withdrawal, at the end */
    uint32_t down_us, status_us, up_us;
};

/*
 * 1-6, changes nothing but 5's answers.  @owned: the caller's session is one 1 allows;
 * @given_up: 2.  @first: the read-only block's check, which keeps the signatures; the second is
 * right before the SEP.
 */
enum hv_s2r_pmp_check hv_s2r_pmp_check(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io,
                                       bool owned, bool given_up, bool first);
/* 17-18, 20: withdraw device requests (DVFS then PS-REQ) before display/GPU power down. */
void hv_s2r_pmp_withdraw(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io);
/* 19: restore withdrawn requests (on wake or on refusal rollback).  Returns false on crash/fault.
 */
bool hv_s2r_pmp_restore_requests(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io,
                                 bool wait_ack);
/* 7: after the last refusal.  Never calls the sleep off. */
void hv_s2r_pmp_stop(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io);
/* 8-15: once the SoC is back, under the watchdog.  WOKE: the caller resumes its servicing. */
enum hv_s2r_pmp_wake hv_s2r_pmp_woke(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io);

#endif
