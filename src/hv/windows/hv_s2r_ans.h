/* SPDX-License-Identifier: MIT */
/*
 * The SSD's coprocessor (ANS) across a sleep of the SoC under Windows.  Windows' storage driver
 * (Glass AppleNvme) owns the controller, its queues and its RTKit session; aura only checks that
 * the driver has shut the controller down for a sleep, and then makes the coprocessor's last
 * stop, which nothing in Windows can make: it has to come after every refusal, with every core
 * but one off.
 *
 * Follows the Linux driver's T8142 path (drivers/nvme/host/apple.c, apple_nvme_sleep_shutdown()
 * and apple_nvme_sleep_last_stop(); drivers/soc/apple/rtkit.c, apple_rtkit_sleep_idle_polled();
 * drivers/soc/apple/sleep.c, apple_sleep_coproc_run_off(); GPL-2.0-only OR MIT).  Not the T6050
 * path (apple-m5-sleep.h): T8142's hardware entry has no m5_sleep policy, its mailbox reports no
 * idle status (only "apple,t6050-asc-mailbox" does), and it holds no ans_hold.
 *
 * What the driver has done before it votes (the contract; Glass AppleNvmeSleepCore.h has its
 * side): nothing in flight and nothing accepted, the data flushed, CC.SHN written with Apple's
 * sleep value (both bits, NVME_CC_SHN_SUSPEND in nvme.c) while CC.EN stays set, CSTS.SHST read
 * complete, its RTKit session still running and its SART left open.  Its own stop for a reboot
 * (SHN normal, then EN cleared, RTKit put to sleep) is not that, and is refused here (3).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  Before anything is armed, and again right before the SEP is told: each refuses, nothing to undo
 *
 *  1. aura has no ANS window in the ADT (no "ans" node, no NVMe registers, no mailbox): nobody
 *     could stop it, and the PCIe block's domains go with it.  No sleep (NO_ANS).
 *  2. The ANS domain is off, or reads half on.  A read of its registers would hang.  Nothing is
 *     read behind it; no sleep (OFF).  (On Windows the boot disk is never off.)
 *  3. The driver has not shut the controller down for a sleep: EN clear, SHN not the sleep value,
 *     SHST not complete, or a fatal status (CFS).  I/O may be in flight, or the driver stopped it
 *     for a reboot and its RTKit is asleep.  Linux checks only SHST at its last check; EN and
 *     SHN are checked too, since here the driver is another system.  No sleep (NOT_SHUT,
 *     FATAL).  This is checked whatever the guest's vote says: the vote is the guest's word,
 *     this is the controller's.
 *  4. The coprocessor is not running (RUN clear): the driver's RTKit is down, and the idle
 *     request would never be answered.  No sleep (NOT_RUNNING).  The status word does not
 *     tell: a coprocessor that only waits for work reads stopped and idle too (0x6e with RUN
 *     set in 88 of 100 reads of a J815's ANS under a running Linux).
 *  5. A message from the coprocessor waits in the mailbox, and stays there: with the controller
 *     shut down nobody has a reason to read it.  A notification is taken and answered here as
 *     the stop does (7), one at a time and only with room for the answer.  Anything else is
 *     somebody's: no sleep (BUSY), with the message for the log, as when there is no room to
 *     send.  It is looked at again right before the SEP is told.
 *  6. A register read faults.  Nothing more is read; no sleep (FAULT).
 *
 *  The last stop: after the SEP is told, before the PCIe block goes down; nothing calls it off
 *
 *  7. A message comes in while the idle is waited for.  The RTKit notifications Linux answers
 *     while polling (a syslog entry, IOReport's two kinds) are echoed, or the firmware does not
 *     go idle; the two power acknowledgments are read; anything else is counted (other) and
 *     dropped: with the controller shut down it is nobody's, and the guest's RTKit session does
 *     not survive the sleep (A3 in the survey: the driver starts again from a warm restart).
 *     An OSLOG counter is echoed too where the caller asks (oslog_echo): Linux echoes them on
 *     T8142 for every RTKit coprocessor but the GPU (rtkit.c, apple_rtkit_polled_rx()), since a
 *     firmware with a counter left unechoed takes no AP power notice.
 *  8. No room to send, or no acknowledgment: every wait is bounded (HV_S2R_ANS_ROOM_US,
 *     HV_S2R_ANS_ACK_US, HV_S2R_ANS_DOWN_US), the first that runs out is noted (stop_error) and
 *     the rest still runs, as in Linux: from the first idle message only a real sleep brings it
 *     back, and the watchdog is the net.  Echoes owed when a wait ends are dropped and counted.
 *  9. An acknowledgment that names another state, or the AP's echo before the IOP's request: the
 *     AP idle is done when its acknowledgment reads IDLE; the IOP idle only when an
 *     acknowledgment of the IOP request reads IDLE (an IOP state from before does not count).
 * 10. The coprocessor acknowledges and never reads stopped: noted after HV_S2R_ANS_DOWN_US.
 * 11. The receive side stays on and the coprocessor's last words raise an interrupt that nobody
 *     takes: it is turned off after the idle, as Linux does, and RUN is cleared twice
 *     (apple_sleep_coproc_run_off()).
 * 12. A register faults during the stop: noted (faulted), and the rest still runs, as for 8.
 * 13. The stop runs without a check that went through, or twice: it does nothing then.
 *
 *  On the way back
 *
 * 14. The mailbox comes back with its receive side off (the sleep did not take its power, or a
 *     wake came early): woke() turns it on again, only after a stop that turned it off, and only
 *     once.  A domain that reads off then is not touched (woke_off, for the report), and the
 *     stop's mark is cleared either way, as it is by a check that goes through: a mark left
 *     standing would skip the next sleep's stop and lower the domains under a running SSD.
 *     It does nothing else: the warm restart, the run bit, the SART and the controller are the
 *     driver's, after it sees the SoC generation move (AppleSocSleepGate.h, 10).
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_ANS_H
#define HV_S2R_ANS_H

#include <stdbool.h>
#include <stdint.h>

/* The NVMe window (ADT ans reg[9] on T8142, as nvme.c reads it) */
#define HV_S2R_ANS_CC             0x14
#define HV_S2R_ANS_CC_EN          (1U << 0)
#define HV_S2R_ANS_CC_SHN         (3U << 14)
#define HV_S2R_ANS_CC_SHN_SUSPEND (3U << 14) /* Apple's sleep value: both bits */
#define HV_S2R_ANS_CSTS           0x1c
#define HV_S2R_ANS_CSTS_CFS       (1U << 1)
#define HV_S2R_ANS_CSTS_SHST      (3U << 2)
#define HV_S2R_ANS_CSTS_SHST_DONE (2U << 2)

/* The coprocessor's CPU window (ADT ans reg[0]) */
#define HV_S2R_ANS_CPU_CONTROL     0x44
#define HV_S2R_ANS_CPU_CONTROL_RUN (1U << 4)
#define HV_S2R_ANS_CPU_STATUS      0x48
#define HV_S2R_ANS_CPU_STATUS_DOWN ((1U << 1) | (1U << 5)) /* stopped and idle */

/* RTKit's management endpoint, and the notifications answered while polling */
#define HV_S2R_ANS_EP_MGMT         0
#define HV_S2R_ANS_EP_SYSLOG       2
#define HV_S2R_ANS_EP_IOREPORT     4
#define HV_S2R_ANS_EP_OSLOG        8
#define HV_S2R_ANS_TYPE_SHIFT      52
#define HV_S2R_ANS_TYPE(msg)       ((uint32_t)(((msg) >> HV_S2R_ANS_TYPE_SHIFT) & 0xff))
#define HV_S2R_ANS_STATE(msg)      ((uint32_t)((msg) & 0xffff))
#define HV_S2R_ANS_IOP_PWR         0x6
#define HV_S2R_ANS_IOP_PWR_ACK     0x7
#define HV_S2R_ANS_AP_PWR          0xb /* its acknowledgment has the same type */
#define HV_S2R_ANS_PWR_IDLE        0x201
#define HV_S2R_ANS_SYSLOG_LOG      5
#define HV_S2R_ANS_IOREPORT_NOTE1  0x8
#define HV_S2R_ANS_IOREPORT_NOTE2  0xc
#define HV_S2R_ANS_OSLOG_TYPE(msg) ((uint32_t)((msg) >> 56))
#define HV_S2R_ANS_OSLOG_LOG       2

#define HV_S2R_ANS_POLL_US 10
#define HV_S2R_ANS_ROOM_US 200000 /* Linux's 20000 polled steps of 10 us */
#define HV_S2R_ANS_ACK_US  200000
#define HV_S2R_ANS_DOWN_US 5000
#define HV_S2R_ANS_ECHOES  16

/* The two windows and the mailbox.  Plain functions, for the tests. */
struct hv_s2r_ans_io {
    void *ctx;
    bool (*powered)(void *ctx); /* the ANS domain reads on (2) */
    uint32_t (*nvme_r32)(void *ctx, uint32_t offset);
    uint32_t (*cpu_r32)(void *ctx, uint32_t offset);
    void (*cpu_w32)(void *ctx, uint32_t offset, uint32_t val);
    bool (*can_send)(void *ctx);
    bool (*can_recv)(void *ctx);
    bool (*send)(void *ctx, uint64_t msg0, uint32_t ep);
    bool (*recv)(void *ctx, uint64_t *msg0, uint32_t *ep);
    void (*recv_enable)(void *ctx, bool on);
    bool (*faulted)(void *ctx); /* an access since the caller began faulted */
    void (*delay_us)(void *ctx, uint32_t us);
    bool oslog_echo; /* 7: echo OSLOG counters, as Linux does on T8142 */
};

enum hv_s2r_ans_check {
    HV_S2R_ANS_OK = 0,
    HV_S2R_ANS_NO_ANS,      /* 1 */
    HV_S2R_ANS_OFF,         /* 2 */
    HV_S2R_ANS_NOT_SHUT,    /* 3 */
    HV_S2R_ANS_FATAL,       /* 3 */
    HV_S2R_ANS_NOT_RUNNING, /* 4 */
    HV_S2R_ANS_BUSY,        /* 5 */
    HV_S2R_ANS_FAULT,       /* 6 */
};

/* The first of the stop's waits that ran out (8, 9, 10), or none */
enum hv_s2r_ans_stop_error {
    HV_S2R_ANS_STOP_OK = 0,
    HV_S2R_ANS_STOP_NOT_CHECKED, /* 13 */
    HV_S2R_ANS_STOP_AP_ROOM,
    HV_S2R_ANS_STOP_AP_SEND,
    HV_S2R_ANS_STOP_AP_ACK,
    HV_S2R_ANS_STOP_IOP_ROOM,
    HV_S2R_ANS_STOP_IOP_SEND,
    HV_S2R_ANS_STOP_IOP_ACK,
    HV_S2R_ANS_STOP_IOP_STATE, /* 9: acknowledged, not IDLE */
    HV_S2R_ANS_STOP_NOT_DOWN,  /* 10 */
};

/* Cleaned to memory with aura's image, and after the stop. */
struct hv_s2r_ans {
    bool checked; /* the last check went through, for the stop that follows it (13) */
    bool stopped; /* 14: the receive side was turned off */
    /* 7: echoes owed, oldest first */
    uint64_t echo[HV_S2R_ANS_ECHOES];
    uint32_t echo_ep[HV_S2R_ANS_ECHOES];
    uint32_t echoes;
    /* for the caller's report */
    enum hv_s2r_ans_stop_error stop_error;
    uint32_t cc, csts; /* as the last check read them */
    uint32_t control;  /* the CPU's, as the last check read it */
    uint32_t status;   /* the CPU's, in the last check and after the stop */
    uint32_t ap_state; /* the last acknowledged states */
    uint32_t iop_state;
    uint32_t stop_us;   /* time spent waiting in the stop */
    uint32_t seen;      /* messages read in the stop */
    uint32_t echoed;    /* 7 */
    uint32_t other;     /* 5, 7: dropped, nobody's */
    uint64_t other_msg; /* the last of them */
    uint32_t other_ep;
    uint32_t echoes_dropped; /* 8 */
    bool faulted;            /* 12 */
    bool woke_off;           /* 14: the domain read off at the wake; nothing was turned on */
};

/*
 * 5: answers what the coprocessor has waiting, as the stop would.  false when something else came
 * (@other_msg), when there is no room to send, or on a fault.
 */
bool hv_s2r_ans_drain(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io);
/*
 * 1-6: changes nothing the coprocessor or its driver sees but 5's answers.  @have: aura found the
 * windows and the mailbox in the ADT.  Called in the read-only block before anything is armed, and
 * again right before the SEP is told; only an OK from the second lets the stop run.
 */
enum hv_s2r_ans_check hv_s2r_ans_check(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io,
                                       bool have);
/*
 * 7-10, 13: the first half of the stop alone: the notifications answered and both idle requests
 * made.  false when no check went through, or after a stop: nothing was sent.  For a caller with
 * more than one coprocessor to idle before any of them stops (hv_s2r_t8142_gpu.c).
 */
bool hv_s2r_ans_idle(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io);
/* 7-13: after the last refusal, before the PCIe block goes down.  Never calls the sleep off. */
void hv_s2r_ans_stop(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io);
/*
 * For a caller that checks its coprocessor itself (hv_s2r_pmp.c): marks the check as gone
 * through, so the next stop runs (13), and clears an earlier stop's mark (14).
 */
void hv_s2r_ans_arm(struct hv_s2r_ans *s);
/* 14: once the PCIe block and its domains are back, under the watchdog. */
void hv_s2r_ans_woke(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io);

#endif
