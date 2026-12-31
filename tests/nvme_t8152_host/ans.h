/* SPDX-License-Identifier: MIT */
#ifndef NVME_T8152_HOST_ANS_H
#define NVME_T8152_HOST_ANS_H

#include "stubs.h"

/* How the model's firmware behaves. Times in us; ans_reset() sets what a J873g logged. */
struct ans_behaviour {
    u64 start;       /* CC.EN set to CSTS.RDY set */
    u64 recovery;    /* how much longer the first start takes, see ans_recover() */
    u64 work;        /* its own work in a start that follows a normal shutdown */
    u64 disable;     /* CC.EN clear to CSTS.RDY clear */
    bool no_quiesce; /* never acknowledges the quiesce */
    bool crash_in_quiesce;
    bool never_ready; /* a restarted controller stays not ready */
    u8 refuses;       /* what a restarted controller fails: 5 to create a CQ, 1 an SQ */
    bool flush_fails;
};
extern struct ans_behaviour ans;

void ans_reset(void);
void ans_wait(u64 usec);
/* The firmware logs @count records, and waits for each to be acknowledged. */
void ans_log(unsigned count);
void ans_crash(void);
/* The Mac's last boot ended with no normal shutdown of the controller, as one that failed does. */
void ans_recover(void);
/* What the ADT says of ANS: BIT(0) nvme-secure-reg-layout (T8152), BIT(1) nvme-secure-bar (M4) */
extern u32 ans_adt;
/* A stage that leaves its session running deletes its I/O queues and nothing else. */
void ans_leave_running(void);
/* The next owner's fresh handshake: whether the firmware would answer it with its HELLO. */
bool ans_answers_hello(void);
unsigned ans_sart_used(void);
unsigned ans_unanswered(void);
/* Whether the last session ended in a normal shutdown, as iBoot's does. */
bool ans_shut_down(void);
/* What a power cut right now would leave of block @lba. */
u32 ans_on_flash(u64 lba);
/* Rules of the interface that were broken; each is printed as it happens. */
unsigned ans_broken_rules(void);

#endif
