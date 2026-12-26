/* SPDX-License-Identifier: MIT */
/*
 * The SMC's part of a sleep of the SoC under Windows: the warning and the commit's notices on the
 * way down, the notices back after the wake.  Follows the Linux SMC driver's last stop and wake for
 * the M5 (drivers/mfd/macsmc.c, apple_smc_last_stop() and apple_smc_sleep_wake() with
 * apple_smc_t8142_hw; GPL-2.0-only OR MIT).  winsleep=5 calls it (hv_s2r_soc.h, 18).  The gaps and
 * the pmVC values are the M5's: only the T8142 path may call it until another SoC's are checked.
 *
 * The SMC keeps running through the sleep, on the session Windows's SMC driver opened.  Windows is
 * frozen for all of this and never learns that the SoC slept, so both halves are sent from here,
 * polled, on the guest's own mailbox:
 *
 *     hv_s2r_smc_prepare()    may refuse; the SMC is sent nothing
 *     hv_s2r_smc_look()       the same look again, right before the caller's last refusal
 *       the SEP's sleep request, the other coprocessors' stops: no refusal after this point
 *     hv_s2r_smc_stop()       slpw, 40 ms, pmVC = 0x101, 152 ms, slpa, 1 ms, AP idle, 1 ms
 *       hv_s2r_t8142.h / hv_s2r_t8142_commit.h: the domains, the commit
 *   -- sleep, wake --
 *     hv_s2r_smc_wake()       AP on, MBSE and MBSW read, waka, 15 ms, pmVC = 0x100
 *
 * Each gap starts at the answer of the command before it, as in Linux.  Linux also reads MSLD (the
 * lid) after the wake, for its display; that is the guest's to read, so it is not read here.
 * Two choices differ from Linux: pmVC is taken back after the wake whenever it went out, answered
 * or not (Linux only when answered, though it notes the request may have landed either way), and
 * wake() waits for an answer still owed before it sends more (Linux lets it fail the next
 * command's id check).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. The SMC is warned and then the SoC does not sleep.  A warned SMC has been seen to stop its
 *     fans until a later sleep completes.  prepare() makes every check; stop() has no way out, and
 *     the caller calls it only after its own last refusal.  Once stop() ran, the sleep or a reset
 *     follows, and wake() follows either way.
 *  2. The SMC reads a key's value from the buffer its session's INITIALIZE gave.  Sending another
 *     INITIALIZE here could move it under the guest's driver, so none is sent: the caller passes
 *     the guest's buffer, and prepare() refuses one that is 0, not on a 4-byte boundary (the
 *     window is device memory, read and written a word at a time, hv_s2r_smc_sram_out() and
 *     _in()), or whose 8 bytes are not inside the SMC's SRAM window the caller took from the
 *     ADT (hv_s2r_smc_buffer_ok()).  The SRAM is in no node's reg: it is the SMC nub's
 *     region-base, taken as an absolute address as aura's rtkit takes it on T8152 (inferred, not
 *     read from a reg), and it is taken only
 *     where it lies inside /arm-io's device ranges (hv_s2r_smc_window()); a bus address, or
 *     anything else, leaves the SMC alone.
 *  3. Messages wait in the outbox: the guest's driver reads it only around its own commands.
 *     prepare() takes them as Linux does before its last stop, and answers the system endpoints'
 *     (5), each only with room for its answer.  It refuses once for a lid or button event among
 *     them, which the guest's driver finds by reading the state, and for anything else.  A
 *     command's answer is never there: the guest's driver votes only with nothing in flight.
 *  4. An event (lid, button, battery) arrives on the way down: it is taken from the outbox here
 *     and never reaches the guest.  Until its AP idle notice the SMC only sends the lid and the
 *     button as events, as Linux has it (macsmc_input_pm_notify()), so nothing wakes the Mac for
 *     them later.  look() refuses for one that came since prepare().  One that comes during stop()
 *     is counted (@events, @last_event); for the button pressed or the lid opened the caller
 *     brings the alarm forward (hv_s2r_smc_called()).  After a sleep the guest re-reads its state
 *     instead of relying on events; @mbsw says what woke it, and AURASTBY op 12 passes that on
 *     (hv_s2r_smc_wake_word()), with what was taken here: a press that woke the Mac, or came while
 *     it went down, may be over before the guest can look at the button.
 *  5. A system endpoint waits for its answer (syslog, ioreport, the OSLog write count) and the SMC
 *     does not go idle.  Those are answered as the guest's RTKit would, ahead of anything else,
 *     when the inbox takes them (held meanwhile, up to HV_S2R_SMC_OWED, never waited for);
 *     anything else is counted (@foreign).
 *  6. A dead SMC holds the boot core.  Each command waits at most HV_S2R_SMC_REPLY_US, for a free
 *     inbox and its answer together; the first one unanswered leaves out the rest of that half, as
 *     Linux does.  stop() as a whole stays within HV_S2R_SMC_STOP_MAX_US.
 *  7. An answer given up on arrives after the wake and matches one of the guest's 4-bit ids.
 *     wake() first waits (bounded) for any answer still owed; if one stays missing, @late is set,
 *     @wake_failed names the step it belongs to, nothing more goes to the SMC, and the caller has
 *     the guest's driver start its session over.  The SMC may then still be warned (slpw out,
 *     waka not: @warned without @waka_sent) and hold pmVC (@pmvc_sent without @pmvc_back_sent):
 *     the caller passes both on (hv_s2r_smc_word()), and the guest's driver sends waka and
 *     pmVC = 0x100 on its new session.
 *  8. The idle notice was sent and the wake half is not: every later SMC command fails.  wake()
 *     sends the AP on notice whenever stop() sent (or tried) the idle notice, and waka (and pmVC
 *     back) whenever slpw went out.  It does nothing when stop() sent nothing.
 *  9. The SMC's own processor must keep running: nothing here changes its power state or its CPU
 *     (rtkit_idle(), rtkit_sleep() and smc_shutdown() would; they are not used).
 * 10. Message ids: the guest's driver keeps its own count, which is not known here.  The ids used
 *     here run on from @next_id.  The firmware echoes them; whether it checks their order is not
 *     known (none of aura's, Linux's or Glass's sessions start from the others' count).  The
 *     word gives the guest the next one.
 * 11. The guest's buffer is registered, but a command of the guest's is still in flight (3).  Its
 *     answer can carry the same 4-bit id as slpw's and be taken for it.  Registering the buffer
 *     is not consent to a sleep: the consent is the guest's SOC_ALLOW (hv.h), which its power
 *     driver gives only once the SMC driver voted with nothing in flight.
 */

#ifndef HV_S2R_SMC_H
#define HV_S2R_SMC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HV_S2R_SMC_ENDPOINT 0x20

/* Linux apple_smc_sleep_after_peers() gaps (macsmc.c), in microseconds. */
#define HV_S2R_SMC_WARN_US      192000 /* slpw to slpa */
#define HV_S2R_SMC_PMVC_US      40000  /* slpw to pmVC, when use_pmvc is set */
#define HV_S2R_SMC_ARM_US       6000   /* slpa to the idle notice (SMC_SLEEP_ARM_MS) */
#define HV_S2R_SMC_IDLE_US      30000  /* after the idle notice (SMC_SLEEP_IDLE_MS) */
#define HV_S2R_SMC_WAKE_PMVC_US 15000  /* waka to pmVC */
#define HV_S2R_SMC_PMVC_SLEEP   0x101
#define HV_S2R_SMC_PMVC_WAKE    0 /* SMC_PMVC_AWAKE */

/* Linux allows 5 s per command; one of those would outlast the commit's 5 s watchdog. */
#define HV_S2R_SMC_REPLY_US 100000
#define HV_S2R_SMC_POLL_US  100
#define HV_S2R_SMC_OWED     4 /* answers to syslog, ioreport, oslog the inbox has not taken yet */
/* slpw + pmVC + slpa + the idle notice, each to its full wait, and the gaps. */
#define HV_S2R_SMC_STOP_MAX_US                                                                     \
    (HV_S2R_SMC_WARN_US + HV_S2R_SMC_ARM_US + HV_S2R_SMC_IDLE_US + 4 * HV_S2R_SMC_REPLY_US)

/* The guest's mailbox to the SMC, and its SRAM.  Plain functions, so a host test can stand in. */
struct hv_s2r_smc_io {
    void *ctx;
    bool (*can_send)(void *ctx);
    bool (*can_recv)(void *ctx); /* a message waits; takes nothing */
    bool (*send)(void *ctx, uint64_t msg0, uint32_t ep);
    bool (*recv)(void *ctx, uint64_t *msg0, uint32_t *ep); /* false: nothing waiting */
    void (*sram_write)(void *ctx, uint64_t pa, const void *buf, size_t size);
    void (*sram_read)(void *ctx, uint64_t pa, void *buf, size_t size);
    void (*udelay)(void *ctx, uint32_t us);
};

enum hv_s2r_smc_refusal {
    HV_S2R_SMC_OK = 0,
    HV_S2R_SMC_NO_BUFFER,  /* 0, or its 8 bytes not inside the SRAM window */
    HV_S2R_SMC_BUSY,       /* an event was among the messages waiting, or one still waits (3) */
    HV_S2R_SMC_INBOX_FULL, /* the SMC does not take a message now */
};

/* The step where a half stopped: the first command not answered, or none. */
enum hv_s2r_smc_step {
    HV_S2R_SMC_STEP_NONE = 0,
    HV_S2R_SMC_STEP_SLPW,
    HV_S2R_SMC_STEP_PMVC,
    HV_S2R_SMC_STEP_SLPA,
    HV_S2R_SMC_STEP_IDLE,
    HV_S2R_SMC_STEP_AP_ON,
    HV_S2R_SMC_STEP_MBSE,
    HV_S2R_SMC_STEP_MBSW,
    HV_S2R_SMC_STEP_WAKA,
    HV_S2R_SMC_STEP_PMVC_BACK,
    HV_S2R_SMC_STEPS,
};
_Static_assert(HV_S2R_SMC_STEPS <= 16, "a step is four bits of hv_s2r_smc_word()");

struct hv_s2r_smc {
    /* in */
    uint64_t sram_base, sram_size; /* from the ADT */
    uint64_t shmem;                /* the guest's session buffer */
    uint32_t next_id;              /* prepare() sets 0; the caller may set it after */

    bool ready; /* prepare() passed; stop() and wake() do nothing otherwise */

    /* what stop() sent; wake() goes by these */
    bool warned;    /* slpw went out */
    bool pmvc_sent; /* pmVC = 0x101 went out */
    bool idle_sent; /* the idle notice went out, answered or not */

    /* what wake() sent: the SMC is no longer warned, no longer holds pmVC */
    bool waka_sent;
    bool pmvc_back_sent;

    /* the command waiting for its answer, if any */
    bool pending;
    uint8_t pending_id;
    uint64_t answer; /* the last answer taken */

    /* answers owed to the SMC's system endpoints, sent first whenever the inbox takes one */
    struct {
        uint64_t msg;
        uint32_t ep;
    } owed[HV_S2R_SMC_OWED];
    uint32_t owed_n;

    /* results */
    bool use_pmvc; /* false on T8142 (Linux macsmc.c has no apple,sleep-pmvc on T8142) */
    enum hv_s2r_smc_step stop_failed, wake_failed;
    uint8_t first_result; /* first nonzero SMC result byte */
    bool late;            /* an answer still owed when wake() returned */
    bool idle_acked, on_acked;
    uint32_t mbse; /* read after the wake */
    uint64_t mbsw; /* the wake record */
    bool mbsw_valid;
    uint32_t events, last_event, foreign, echoed;
    bool pressed, opened;      /* 4: the button, the lid, among the events taken */
    uint32_t stop_us, wake_us; /* the sum of the waits each half made */
};

/* 2: where a window lies against /arm-io's "ranges" (@bytes long; child, parent, size, two
 * words each).  DEVICE: inside one parent span, which aura maps as device memory.  BUS: inside a
 * child span only, a bus address. */
enum hv_s2r_smc_window {
    HV_S2R_SMC_WINDOW_NONE = 0,
    HV_S2R_SMC_WINDOW_DEVICE,
    HV_S2R_SMC_WINDOW_BUS,
};

static inline bool hv_s2r_smc_span_has(uint64_t start, uint64_t len, uint64_t base, uint64_t size)
{
    return base >= start && base - start < len && size <= len - (base - start);
}

static inline enum hv_s2r_smc_window hv_s2r_smc_window(const uint32_t *ranges, uint32_t bytes,
                                                       uint64_t base, uint64_t size)
{
    enum hv_s2r_smc_window w = HV_S2R_SMC_WINDOW_NONE;

    if (!ranges || !size || base + size < base)
        return w;
    for (uint32_t i = 0; i + 6 <= bytes / 4; i += 6) {
        uint64_t child = ranges[i] | (uint64_t)ranges[i + 1] << 32;
        uint64_t parent = ranges[i + 2] | (uint64_t)ranges[i + 3] << 32;
        uint64_t len = ranges[i + 4] | (uint64_t)ranges[i + 5] << 32;

        if (hv_s2r_smc_span_has(parent, len, base, size))
            return HV_S2R_SMC_WINDOW_DEVICE;
        if (hv_s2r_smc_span_has(child, len, base, size))
            w = HV_S2R_SMC_WINDOW_BUS;
    }
    return w;
}

/* 2: @size bytes to and from the window at @pa (4-aligned), a 32-bit access at a time, little
 * endian; a short tail reads its word first and keeps the bytes past @size. */
static inline void hv_s2r_smc_sram_out(uint64_t pa, const void *buf, size_t size,
                                       uint32_t (*r32)(uint64_t), void (*w32)(uint64_t, uint32_t))
{
    const uint8_t *b = buf;

    for (size_t i = 0; i < size; i += 4) {
        uint32_t w = size - i < 4 ? r32(pa + i) : 0;

        for (size_t j = 0; j < 4 && i + j < size; j++)
            w = (w & ~(0xffU << (8 * j))) | (uint32_t)b[i + j] << (8 * j);
        w32(pa + i, w);
    }
}

static inline void hv_s2r_smc_sram_in(uint64_t pa, void *buf, size_t size,
                                      uint32_t (*r32)(uint64_t))
{
    uint8_t *b = buf;

    for (size_t i = 0; i < size; i += 4) {
        uint32_t w = r32(pa + i);

        for (size_t j = 0; j < 4 && i + j < size; j++)
            b[i + j] = (uint8_t)(w >> (8 * j));
    }
}

/* 2: @shmem's 8 bytes inside the window @base, @size, on a 4-byte boundary. */
static inline bool hv_s2r_smc_buffer_ok(uint64_t base, uint64_t size, uint64_t shmem)
{
    return shmem && !(shmem & 3) && size >= 8 && base + size >= base && shmem >= base &&
           shmem - base <= size - 8;
}

/*
 * 7, 10: AURASTBY op 7's answer (HV_STANDBY_CTL_SOC_SMC_BUFFER, hv.h), for the guest's SMC driver
 * after a change of op 6's word: what the last sleep's two halves left it.  @wakes is op 6's count
 * of that sleep (0: none yet this boot).  HV_S2R_SMC_WORD_ACCEPTED is always set, so an aura
 * without the op (x0 = 0) reads as a refusal.
 */
#define HV_S2R_SMC_WORD_WAKES       0xffffffffULL
#define HV_S2R_SMC_WORD_LATE        (1ULL << 32) /* an answer may land on the guest's next id */
#define HV_S2R_SMC_WORD_WARNED      (1ULL << 33) /* slpw out, waka not: the guest sends waka */
#define HV_S2R_SMC_WORD_PMVC        (1ULL << 34) /* 0x101 out, 0x100 not: the guest sends it */
#define HV_S2R_SMC_WORD_STOP_FAILED 35           /* 4 bits, enum hv_s2r_smc_step */
#define HV_S2R_SMC_WORD_WAKE_FAILED 39           /* 4 bits */
#define HV_S2R_SMC_WORD_NEXT_ID     43           /* 4 bits: the next id after aura's */
#define HV_S2R_SMC_WORD_EVENTS      47           /* 8 bits, at most 255: events taken here (4) */
#define HV_S2R_SMC_WORD_FOREIGN     55           /* 8 bits, at most 255 (5) */
#define HV_S2R_SMC_WORD_ACCEPTED    (1ULL << 63)
/* what the guest owes the SMC: the next sleep waits for it (hv_s2r_soc.h, 19) */
#define HV_S2R_SMC_WORD_OWED (HV_S2R_SMC_WORD_LATE | HV_S2R_SMC_WORD_WARNED | HV_S2R_SMC_WORD_PMVC)

static inline uint64_t hv_s2r_smc_word(const struct hv_s2r_smc *s, uint32_t wakes)
{
    uint64_t w = HV_S2R_SMC_WORD_ACCEPTED | wakes;

    if (s->late)
        w |= HV_S2R_SMC_WORD_LATE;
    if (s->warned && !s->waka_sent)
        w |= HV_S2R_SMC_WORD_WARNED;
    if (s->pmvc_sent && !s->pmvc_back_sent)
        w |= HV_S2R_SMC_WORD_PMVC;
    w |= (uint64_t)(s->stop_failed & 15) << HV_S2R_SMC_WORD_STOP_FAILED;
    w |= (uint64_t)(s->wake_failed & 15) << HV_S2R_SMC_WORD_WAKE_FAILED;
    w |= (uint64_t)(s->next_id & 15) << HV_S2R_SMC_WORD_NEXT_ID;
    w |= (uint64_t)(s->events > 255 ? 255 : s->events) << HV_S2R_SMC_WORD_EVENTS;
    w |= (uint64_t)(s->foreign > 255 ? 255 : s->foreign) << HV_S2R_SMC_WORD_FOREIGN;
    return w;
}

/*
 * 4: AURASTBY op 12's answer (HV_STANDBY_CTL_SOC_WAKE_RECORD, hv.h): what the SMC says woke the AP
 * from the last sleep.  Which bit of MBSW is which event is the machine's: the ADT's smc-pmu names
 * them (event_name-bit<n>), and only the button and the lid have a meaning here.  Bits 0..31 are
 * op 6's count of that sleep.  None of BUTTON, LID, OTHER: nothing the SMC watches, such as the
 * PMU's alarm.  HV_S2R_SMC_WAKE_VALID is always set, so an aura without the op reads as 0.
 */
#define HV_S2R_SMC_WAKE_BUTTON (1ULL << 32)
#define HV_S2R_SMC_WAKE_LID    (1ULL << 33) /* opened or shut: the guest reads which */
#define HV_S2R_SMC_WAKE_OTHER  (1ULL << 34)
#define HV_S2R_SMC_WAKE_UNREAD (1ULL << 35) /* the SMC did not give its record */
#define HV_S2R_SMC_WAKE_VALID  (1ULL << 63)

struct hv_s2r_smc_wake_bits {
    uint64_t button, lid; /* masks of MBSW */
};

/* The property that names @bit, at most @len bytes long, as the ADT has it. */
static inline void hv_s2r_smc_wake_name(struct hv_s2r_smc_wake_bits *b, unsigned int bit,
                                        const char *name, uint32_t len)
{
    static const char button[] = "pwrbtn", lid[] = "lid";

    if (!name || bit > 63)
        return;
    if (len >= sizeof(button) && !__builtin_memcmp(name, button, sizeof(button)))
        b->button |= 1ULL << bit;
    if (len >= sizeof(lid) && !__builtin_memcmp(name, lid, sizeof(lid)))
        b->lid |= 1ULL << bit;
}

/* 4: somebody called for the Mac while it went down. */
static inline bool hv_s2r_smc_called(const struct hv_s2r_smc *s)
{
    return s->pressed || s->opened;
}

/* The same for op 12's answer, along with hv_s2r_smc_wake_word(). */
static inline uint64_t hv_s2r_smc_called_word(const struct hv_s2r_smc *s)
{
    return (s->pressed ? HV_S2R_SMC_WAKE_BUTTON : 0) | (s->opened ? HV_S2R_SMC_WAKE_LID : 0);
}

static inline uint64_t hv_s2r_smc_wake_word(const struct hv_s2r_smc_wake_bits *b, bool valid,
                                            uint64_t mbsw, uint32_t wakes)
{
    uint64_t w = HV_S2R_SMC_WAKE_VALID | wakes;

    if (!valid)
        return wakes ? w | HV_S2R_SMC_WAKE_UNREAD : w;
    if (mbsw & b->button)
        w |= HV_S2R_SMC_WAKE_BUTTON;
    if (mbsw & b->lid)
        w |= HV_S2R_SMC_WAKE_LID;
    if (mbsw & ~(b->button | b->lid))
        w |= HV_S2R_SMC_WAKE_OTHER;
    return w;
}

enum hv_s2r_smc_refusal hv_s2r_smc_prepare(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io,
                                           uint64_t sram_base, uint64_t sram_size, uint64_t shmem);
/* After prepare(): whether anything came since.  Another refusal leaves stop() nothing to do. */
enum hv_s2r_smc_refusal hv_s2r_smc_look(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io);
void hv_s2r_smc_stop(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io);
void hv_s2r_smc_wake(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io);

#endif
