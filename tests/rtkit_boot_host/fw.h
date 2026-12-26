/* SPDX-License-Identifier: MIT */
#ifndef RTKIT_BOOT_HOST_FW_H
#define RTKIT_BOOT_HOST_FW_H

#include "stubs.h"

#define FW_MAX_LOG 64

enum {
    FW_OSLOG_REQUEST = BIT(1), /* asks for an OSLog buffer, powers on once it is answered */
    FW_OSLOG_COUNTER = BIT(2), /* sends a log counter, takes no AP quiesce until it is echoed */
    FW_V8_MAILBOX = BIT(3),
    FW_OSLOG_OTHER_CHANNEL = BIT(4),   /* the counter it sends is not channel zero's */
    FW_WARM = BIT(5),                  /* kept state: HELLO after the run bit, no wakeup message */
    FW_WARM_CRASH = BIT(6),            /* warm: crashes after the endpoint map (aura#613) */
    FW_CRASHLOG_OUTSIDE_SART = BIT(7), /* the crash names a log no SART entry covers */
    FW_IDLE_LATE = BIT(8),             /* acknowledges an IDLE 3 s after it is asked (aura#613) */
    FW_IDLE_NEVER = BIT(9),            /* never acknowledges an IDLE */
    FW_IDLE_SEND_FULL = BIT(10),       /* the mailbox stays full for the IOP IDLE: it isn't sent */
    FW_AP_IDLE_NEVER = BIT(11),        /* never acknowledges the AP's IDLE: IOP IDLE isn't sent */
    FW_IDLE_CPU_BUSY = BIT(12),  /* acknowledges IDLE, but its CPU never reaches the idle loop */
    FW_IDLE_COUNTER = BIT(13),   /* sends a log counter after its idle, stops once echoed */
    FW_IDLE_NOT_SHOWN = BIT(14), /* acknowledges the idle, never shows that it stopped */
    /* An SMC a guest OS may have used; none of these: its CPU is stopped (aura#960). */
    FW_SMC_LIVE = BIT(15),   /* session established: no second HELLO, a notification is pending */
    FW_SMC_ASLEEP = BIT(16), /* quiesced: the CPU's run bit is set, silent until it is woken */
    FW_SMC_DEAD = BIT(17),   /* the CPU's run bit is set and nothing is ever answered */
    FW_SMC_GUEST_REPLY = BIT(18),    /* a late guest read reply arrives before the shmem address */
    FW_SMC_BAD_SHMEM_EDGE = BIT(19), /* unaligned / too-close-to-end addresses before real shmem */
    FW_SMC_NO_SRAM_RANGE = BIT(20),  /* ADT omits iop-smc-nub region-base / region-size */
};

struct fw_sent {
    u32 ep;
    u64 msg;
};

struct fw {
    u32 mode;
    u32 epmap;
    u32 started_eps;
    bool cpu_running, iop_on, oslog_answered, counter_echoed, iop_idle, recv_off;
    u32 ap_state;
    u64 oslog_counter_msg;
    struct fw_sent sent[FW_MAX_LOG];
    unsigned n_sent;
    /* The crash log an earlier owner granted (FW_WARM_CRASH), and the one SART entry. */
    u64 crashlog, crashlog_size, sart_base, sart_size;
    char log[8192];
    size_t log_len;
    /* IDLE: how often it was asked, when a late acknowledgement is due, whether one was sent. */
    unsigned idle_asks;
    u64 idle_ack_at;
    bool idle_acked;
    /* The SMC endpoint: answers only once it is up; the last key written to it. */
    bool smc_up;
    u32 smc_key, smc_value;
    unsigned smc_writes;
};

extern struct fw fw;
void fw_reset(void);
void fw_smc_start(u32 mode);
u64 fw_now_us(void);

#endif
