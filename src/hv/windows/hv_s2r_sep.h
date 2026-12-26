/* SPDX-License-Identifier: MIT */
/*
 * The SEP across a sleep of the SoC under Windows.  The SEP runs its own system, which Windows'
 * Touch ID driver talks to through the mailbox aura emulates (hv_sep_j804.c), and does its DMA
 * through a DART of aura's and the firmware's.  It has to be told to sleep, and it has to be
 * woken by a message; both are done here, so the guest's driver only has to be quiet.
 *
 * Follows the Linux SEP driver (drivers/soc/apple/pm_shim.c, sep_pm_commit_stop(), and sep.rs,
 * sleep_kick(); GPL-2.0-only OR MIT) and, for its DART, the Linux DART driver's suspend and
 * resume (drivers/iommu/apple-dart.c).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  Before the SEP is told: each refuses, with nothing to undo here
 *
 *  1. aura has no SEP handoff (no Touch ID in this boot): nobody could tell it, and whether the
 *     SoC sleeps with a SEP that was not told is not known.  No sleep (NO_SEP).
 *  2. A message waits for the guest, in the mailbox or carried from the last sleep (6), or there
 *     is no room to send one: the guest and the SEP are in the middle of something (BUSY).
 *     Looked at on the way down before anything is armed, and once more right before the SEP is
 *     told, as a message may come in between.
 *  3. The power word says it is down already, its DART is locked or its stream 0 is not as aura
 *     set it up, or a register faults: what would be saved is no state to come back to
 *     (NOT_LIVE, FAULT).
 *
 *  From the moment it is told
 *
 *  4. It does not answer, refuses, or goes down without an answer.  The Linux driver panics
 *     where its sleep has no way back; here nothing of the SoC is down yet.  So the sleep is
 *     called off and the SEP is given up: its mailbox is not touched again (its block may be
 *     off, and then a read hangs), Touch ID is gone until a reboot, and no further sleep is
 *     tried this boot (HV_S2R_SOC_FAIL_SEP).
 *  5. It answered but its domain never went down.  The state in the power word says little: a
 *     running SEP reads 0 there too.  DEV_DISABLE, which its power-down sets, is the sign; the
 *     Linux driver does not ask for it on this SoC, so an actual state of 0 is taken after
 *     HV_S2R_SEP_GRACE_US, and that is noted (no_disable).  Neither in HV_S2R_SEP_WAIT_US: 4.
 *     The word is read before the mailbox each time, for the reason in 4.
 *  6. Another message comes in before the answer, or while it wakes.  It is the guest's: kept in
 *     order and given to it before anything new from the mailbox.  More than
 *     HV_S2R_SEP_CARRY of them are counted and dropped (dropped), and the caller says so.
 *
 *  On the way back
 *
 *  7. Its DART is read while its domain is still disabled: that read hangs.  DEV_DISABLE is
 *     cleared first, always.  What hangs all the same ends in the caller's watchdog.
 *  8. The DART lost its state.  It is marked as retained in the ADT, so this is not expected.
 *     The registers its tunables set, and stream 0, which is aura's, are written back as saved.
 *     Streams 1 and 2 are the firmware's: written back only where they read as a reset leaves
 *     them, else left alone.  Stream 0 is then read again: not as saved is 4's end.
 *  9. Its TLB holds something from before.  Flushed for each stream; one that does not finish in
 *     HV_S2R_SEP_TLBI_US is 4's end.
 * 10. The two messages of a SEP that woke do not both come in HV_S2R_SEP_WAKE_US.  The Linux
 *     driver gives it up until a reboot, so 4's end too; which came is kept (seen).
 * 11. Its wake messages reach the guest's driver, which did not ask for them.  They are taken
 *     here; all others are the guest's (6).
 * 12. The wake runs for a sleep that did not tell the SEP, or twice: only once for each stop
 *     that went through (asleep).
 * 13. A polled message that never ends (a mailbox that always says it has one): every loop is
 *     bounded by its time, one message a step.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_SEP_H
#define HV_S2R_SEP_H

#include <stdbool.h>
#include <stdint.h>

/* T8110-type DART; the Linux driver's names */
#define HV_S2R_SEP_DART_TLB_CMD       0x80
#define HV_S2R_SEP_DART_TLB_CMD_BUSY  (1U << 31)
#define HV_S2R_SEP_DART_TLB_CMD_SID   (1U << 8) /* flush the stream in the low byte */
#define HV_S2R_SEP_DART_PROTECT       0x200
#define HV_S2R_SEP_DART_PROTECT_LOCK  (1U << 0)
#define HV_S2R_SEP_DART_ENABLE        0xc00 /* a bit a stream, writing 1 sets it */
#define HV_S2R_SEP_DART_TCR(sid)      (0x1000 + 4 * (sid))
#define HV_S2R_SEP_DART_TCR_TRANSLATE (1U << 0)
#define HV_S2R_SEP_DART_TTBR(sid)     (0x1400 + 4 * (sid))
#define HV_S2R_SEP_DART_TTBR_VALID    (1U << 0)

#define HV_S2R_SEP_STREAMS 3 /* 0 aura's, 1 and 2 the firmware's */
#define HV_S2R_SEP_TUNED   6

/* The SEP's power word */
#define HV_S2R_SEP_PS_ACTUAL      (0xfU << 4)
#define HV_S2R_SEP_PS_DEV_DISABLE (1U << 10)

/* The Linux driver's messages (drivers/soc/apple/proto.rs): endpoint, tag, type, parameter */
#define HV_S2R_SEP_MSG_SLEEP    0x00000000020c0800ULL
#define HV_S2R_SEP_MSG_KICK     0xffffffffa4829303ULL
#define HV_S2R_SEP_REPLY_MASK   0x0000000000ffffffULL
#define HV_S2R_SEP_REPLY_SLEEP  0x0000000000010800ULL
#define HV_S2R_SEP_REPLY_RESULT 0x00000000ff000000ULL /* 0: it will sleep */
#define HV_S2R_SEP_WAKE_MASK    0x0000000000ff00ffULL
#define HV_S2R_SEP_WAKE_FIRST   0x00000000000d0000ULL
#define HV_S2R_SEP_WAKE_SECOND  0x0000000000100000ULL

#define HV_S2R_SEP_POLL_US  20
#define HV_S2R_SEP_WAIT_US  5000000 /* the answer, and the power-down, each */
#define HV_S2R_SEP_GRACE_US 100000
#define HV_S2R_SEP_WAKE_US  2000000
#define HV_S2R_SEP_TLBI_US  100
#define HV_S2R_SEP_CARRY    32

struct hv_s2r_sep_msg {
    uint64_t lo, hi;
};

/* dart-sep's window, the SEP's power word and its mailbox.  Plain functions, for the tests. */
struct hv_s2r_sep_io {
    void *ctx;
    uint32_t (*dart_r32)(void *ctx, uint32_t offset);
    void (*dart_w32)(void *ctx, uint32_t offset, uint32_t val);
    uint32_t (*ps_r32)(void *ctx);
    void (*ps_w32)(void *ctx, uint32_t val);
    bool (*can_send)(void *ctx);
    bool (*can_recv)(void *ctx);
    void (*send)(void *ctx, const struct hv_s2r_sep_msg *m);
    void (*recv)(void *ctx, struct hv_s2r_sep_msg *m);
    void (*recv_enable)(void *ctx, bool on); /* the mailbox's side towards the AP */
    bool (*faulted)(void *ctx);              /* an access since the caller began faulted */
    void (*delay_us)(void *ctx, uint32_t us);
};

struct hv_s2r_sep_dart {
    uint32_t protect, enable;
    uint32_t tcr[HV_S2R_SEP_STREAMS], ttbr[HV_S2R_SEP_STREAMS];
    uint32_t tuned[HV_S2R_SEP_TUNED];
};

/* Cleaned to memory with aura's image, and after the stop. */
struct hv_s2r_sep {
    bool saved;  /* save() went through, for the stop that follows it */
    bool asleep; /* 12 */
    bool lost;   /* 4: nothing touches its mailbox again */
    struct hv_s2r_sep_dart dart;
    struct hv_s2r_sep_msg carry[HV_S2R_SEP_CARRY]; /* 6 */
    uint32_t carry_first, carried, dropped;
    /* for the caller's report */
    bool no_disable;    /* 5 */
    uint32_t answer_us; /* until the answer */
    uint32_t wake_us;   /* until both wake messages */
    uint32_t seen;      /* 10: bit 0 and 1 */
    uint32_t restored;  /* 8: registers written back */
    uint32_t ps;        /* the power word last read */
    uint64_t answer;
};

enum hv_s2r_sep_stop {
    HV_S2R_SEP_STOPPED = 0, /* save(): it can be told */
    HV_S2R_SEP_NO_SEP,      /* 1 */
    HV_S2R_SEP_BUSY,        /* 2 */
    HV_S2R_SEP_NOT_LIVE,    /* 3 */
    HV_S2R_SEP_FAULT,       /* 3 */
    HV_S2R_SEP_LOST,        /* 4, 5, only from stop(), or it was lost before */
};

enum hv_s2r_sep_woke {
    HV_S2R_SEP_WOKE = 0,     /* or it was not asleep (12) */
    HV_S2R_SEP_WOKE_FAULT,   /* 3: a register cannot be read */
    HV_S2R_SEP_WOKE_DART,    /* 8 */
    HV_S2R_SEP_WOKE_TLB,     /* 9 */
    HV_S2R_SEP_WOKE_NO_ROOM, /* the mailbox cannot take the wake message */
    HV_S2R_SEP_WOKE_SILENT,  /* 10 */
};

/* Before anything is armed; reads only.  @have: aura has the SEP's handoff (1). */
enum hv_s2r_sep_stop hv_s2r_sep_save(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io,
                                     bool have);
/* The last thing that may call the sleep off.  Anything but STOPPED and LOST told it nothing. */
enum hv_s2r_sep_stop hv_s2r_sep_stop(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io);
/* Once the SoC's power domains and interrupt controller are back, under a watchdog. */
enum hv_s2r_sep_woke hv_s2r_sep_woke(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io);
/* 6: the next carried message for the guest; false when there is none. */
bool hv_s2r_sep_pop(struct hv_s2r_sep *s, struct hv_s2r_sep_msg *m);

#endif
