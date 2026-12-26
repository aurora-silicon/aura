/* SPDX-License-Identifier: MIT */
/*
 * The MTP and its DART across a sleep of the SoC under Windows.  The MTP keeps running, idle
 * (hv_s2r_mtp.h), while the SoC sleeps, and does its DMA through a translation aura set up
 * (mtp_handoff.c).  So before the commit aura notes that stream's registers, and on the way
 * back, before its poller or any core runs, it finds out whether they are still there.
 *
 * Follows the Linux DART driver's suspend and resume for a DART that keeps its power in a sleep
 * (drivers/iommu/apple-dart.c, apple_dart_save_state(), apple_dart_state_retained() and
 * apple_dart_invalidate_each_stream(); GPL-2.0-only OR MIT): what a J815's dart-mtp takes there,
 * its device tree giving the MTP a translated stream and no handoff property.  Every TCR and
 * TTBR as saved, and Linux only drops the TLB.  The machine's ADT marks dart-mtp no-sleep and
 * gives it no power gate, and no step of the sleep touches an MTP power word.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. The SoC sleeps while the MTP was not told, its answer is missing, or the guest wants it
 *     back on already.  hv_s2r_mtp_rests() is all of it at once: the word the poller left says
 *     idle, with nothing out or pending, and the guest's wish, read again now, is still idle.
 *     Anything else keeps the query's EL2_USER, as before.
 *  2. The poller was cut off in the middle of the mailbox.  It holds a busy flag for that; the
 *     flag set refuses (BUSY).
 *  3. A message of the MTP's waits in its mailbox: its interrupt wakes the SoC at once, or the
 *     MTP waits for an answer through the whole sleep.  One waiting refuses (BUSY); the poller
 *     takes it once the guest runs again.
 *  4. The DART is not as aura left it (a stream off, no table, an invalidation still running) or
 *     the MTP's CPU is not running: what would be saved is no state to come back to.  Refused
 *     (NOT_LIVE), before anything is armed.
 *  5. A register cannot be read (a power domain off): the read faults, and what it returned is
 *     nobody's value.  Every set of reads is checked for a fault after it: FAULT before the
 *     sleep refuses, on the way back it counts as lost.
 *  6. The DART lost its state.  Linux writes the tables and the stream back.  Here nothing is
 *     written: with the DART reset, whether the MTP, its SRAM and the DART's address filter
 *     kept theirs is not known, and its stream reads off, which blocks its DMA.  The MTP is
 *     given up: not polled again, so the keyboard and the trackpad are gone until a reboot,
 *     the guest is not aborted for it, and no further sleep is tried this boot
 *     (HV_S2R_SOC_FAIL_MTP).  If the first runs see this, the write-back is the next step.
 *  7. The registers came back but the MTP's CPU did not run on: lost as well (6).
 *  8. The TLB holds something from before.  Flushed for the stream, as in Linux; one that does
 *     not finish in HV_S2R_MTP_DART_TLBI_US is a DART that cannot be trusted: lost.
 *  9. A refusal after the save, so no sleep: the saved values are written over by the next
 *     save, and the way back only looks at a save it was given (@taken), once.
 * 10. aura has no MTP (no handoff, or another path): nothing is saved, nothing is looked at.
 * 11. The poller's next time lies in a counter from before the sleep.  The caller clears it.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_MTP_DART_H
#define HV_S2R_MTP_DART_H

#include <stdbool.h>
#include <stdint.h>

#include "hv_s2r_mtp.h"

/* T8110-type DART, the registers of one stream; the Linux driver's names */
#define HV_S2R_MTP_DART_TLB_CMD       0x80
#define HV_S2R_MTP_DART_TLB_CMD_BUSY  (1U << 31)
#define HV_S2R_MTP_DART_TLB_CMD_SID   (1U << 8) /* flush the stream in the low byte */
#define HV_S2R_MTP_DART_ENABLE        0xc00     /* a bit a stream */
#define HV_S2R_MTP_DART_TCR           0x1000    /* a word a stream */
#define HV_S2R_MTP_DART_TCR_TRANSLATE (1U << 0)
#define HV_S2R_MTP_DART_TTBR          0x1400 /* a word a stream */
#define HV_S2R_MTP_DART_TTBR_VALID    (1U << 0)

#define HV_S2R_MTP_DART_TLBI_US 100

/* The DART's window, the MTP's CPU and its mailbox.  Plain functions, for the host tests. */
struct hv_s2r_mtp_dart_io {
    void *ctx;
    uint32_t (*r32)(void *ctx, uint32_t offset);
    void (*w32)(void *ctx, uint32_t offset, uint32_t val);
    bool (*cpu_running)(void *ctx);
    bool (*message)(void *ctx); /* one from the MTP waits in the mailbox */
    bool (*faulted)(void *ctx); /* an access since the caller began faulted */
    void (*delay_us)(void *ctx, uint32_t us);
};

/* What the save left: cleaned to memory with aura's image. */
struct hv_s2r_mtp_dart {
    bool taken; /* 9 */
    uint32_t sid;
    uint32_t enable, tcr, ttbr;
};

/* Why the MTP cannot be left to sleep now. */
enum hv_s2r_mtp_save {
    HV_S2R_MTP_SAVE_OK = 0,
    HV_S2R_MTP_SAVE_AWAKE,    /* 1 */
    HV_S2R_MTP_SAVE_BUSY,     /* 2, 3 */
    HV_S2R_MTP_SAVE_NOT_LIVE, /* 4 */
    HV_S2R_MTP_SAVE_FAULT,    /* 5 */
};

/* What the way back found. */
enum hv_s2r_mtp_woke {
    HV_S2R_MTP_WOKE_KEPT = 0, /* or nothing was saved */
    HV_S2R_MTP_WOKE_FAULT,    /* 5 */
    HV_S2R_MTP_WOKE_LOST,     /* 6: a register is not as saved */
    HV_S2R_MTP_WOKE_STOPPED,  /* 7 */
    HV_S2R_MTP_WOKE_TLB,      /* 8 */
};

/* 1: @word as op 8 returns it, @want the guest's wish as it stands now. */
static inline bool hv_s2r_mtp_rests(uint64_t word, uint32_t want)
{
    const uint64_t in_hand = HV_S2R_MTP_WORD_WAITING | HV_S2R_MTP_WORD_PENDING;

    return want == HV_S2R_MTP_WANT_IDLE && (word & HV_S2R_MTP_WORD_ACCEPTED) &&
           (word & HV_S2R_MTP_WORD_IDLE) && !(word & in_hand);
}

/* @rests: hv_s2r_mtp_rests(); @busy: the poller's flag.  Reads only. */
enum hv_s2r_mtp_save hv_s2r_mtp_dart_save(struct hv_s2r_mtp_dart *d,
                                          const struct hv_s2r_mtp_dart_io *io, uint32_t sid,
                                          bool rests, bool busy);
/* Once for each save; writes nothing but the TLB command, and that only if all was kept. */
enum hv_s2r_mtp_woke hv_s2r_mtp_dart_woke(struct hv_s2r_mtp_dart *d,
                                          const struct hv_s2r_mtp_dart_io *io);

#endif
