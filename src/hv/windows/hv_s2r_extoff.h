/* SPDX-License-Identifier: MIT */
/*
 * The external display coprocessors (DCPEXT0, DCPEXT1) put to rest before Windows starts:
 * payload.c's winextoff=<port 0><port 1>, off by default.
 *
 * The boot loader starts both, for a display on a port, and leaves them running and idle.  Their
 * firmware then keeps its own power domains on (blend, timing, compression: the "pipes"), and a
 * sleep of the SoC is refused over them (hv_s2r_t8142_dispext.h, 11).  Only the firmware may
 * take them down, and it does so at the end of its display service's start (endpoint 0x37),
 * finding no display.  Linux's driver starts that service for every port; Windows' driver maps
 * nothing for a port with no cable, so there nobody does.  aura does it here, while it still owns
 * the machine, and stops the firmware as Linux's driver stops an unused port's.
 *
 * The line says for each port whether to (1) or to leave it as it is (0).  A firmware that went
 * idle does not start again before its power was cycled, so a port has one session:
 *
 *     start     the RTKit handshake
 *     service   the display service's start, with the calls it makes to the AP answered
 *     release   the AP's link released through it
 *     idle      the AP and the IOP idle; the CPU stopped
 *
 * The pipes are looked at after each step.  With them still on at the end, the port's own power
 * words are lowered and given back once (a second at most), as Linux lowers them after every stop.
 *
 * Ways this can go wrong, and what is done about it:
 *
 *  1. The firmware does not answer the handshake, or crashes.  Every wait is bounded.  The port
 *     is given up: nothing more is sent to it, it is not started again, and its pipes stay on,
 *     so the sleeps stay refused, as without this.
 *  2. The port cannot be used from here at all (no stream, a table that does not take aura's
 *     pages).  Nothing is sent, and the port is left as it is.
 *  3. The display service is not there (no such endpoint, a firmware version whose calls are not
 *     known: one it does not know crashes it) or does not answer.  The firmware itself still
 *     does: go on to the idle, and send the service nothing more.
 *  4. The firmware does not acknowledge the idle.  Its CPU is not stopped under it; as 1.  With
 *     the idle acknowledged and the CPU not seen to stop, it is stopped as if it had been.
 *  5. The boot hangs in here (a bus stall or an SError: nothing in this file can take one back).
 *     The console is flushed right before the first step and before the power words are
 *     lowered, and in a trial boot the stage's watchdog restarts the Mac.  That is why this is a
 *     line in the payload of its own, and off without it.
 *  6. A coprocessor's registers read without its power stall the bus.  running() reads its power
 *     word first, and nothing of the firmware's is touched once its CPU was stopped.
 *  7. The firmware is still given pages that go away.  Everything it was given (its logs, the
 *     shared memory) stays allocated and mapped for good, also after it was stopped.
 *  8. Those pages collide with what is mapped already, or with what the guest's driver will
 *     map: they get addresses the boot loader's tables have free, outside of the guest driver's
 *     range (the platform's part).
 *  9. A display plugged in later finds the firmware stopped, and after the cycle the DART's
 *     stream without its tables.  The guest's driver starts it cold then; whether that works is
 *     not known.  Another reason for a line of its own.
 * 10. The firmware stops, and its pipes stay on, also over the cycle: the port is reported so
 *     and the sleeps stay refused.  The pipes' own words are never written.
 * 11. The firmware calls the AP and waits for the answer: it takes no idle then.  Each call is
 *     answered, and the mailbox is served until it has been quiet for a while before the idle,
 *     and while the pipes are waited for.
 * 12. The firmware does not see aura's caches: what it reads is cleaned to memory before it is
 *     told, and what it wrote is read from memory.
 * 13. The service's start is a conversation of some 190 calls.  Some are answered only after
 *     calls made back to the firmware, which has it call again before it answers those.  A wrong
 *     answer can stop it for good, crash it, or have it use what it was told.  The answers are
 *     those Linux's driver gives this firmware; a call Linux would hand memory or registers for
 *     is told there are none; the calls inside of each other are bounded; and so is the time for
 *     the whole of it.
 * 14. The firmware is told a register to ask for memory bandwidth in, and may write to it.  It is
 *     the port's own, from the ADT.  Without one the service is not started.
 */

#ifndef HV_S2R_EXTOFF_H
#define HV_S2R_EXTOFF_H

#ifndef __ASSEMBLER__
#include <stdbool.h>
#include <stdint.h>
#endif

#define HV_S2R_EXTOFF_PORTS     2
#define HV_S2R_EXTOFF_SETTLE_US 20000 /* for the pipes to go off after a step */

enum hv_s2r_extoff_step {
    HV_S2R_EXTOFF_START, /* the handshake */
    HV_S2R_EXTOFF_SERVICE,
    HV_S2R_EXTOFF_RELEASE,
    HV_S2R_EXTOFF_IDLE,  /* idle, then the CPU stopped */
    HV_S2R_EXTOFF_CYCLE, /* the port's power words down and back */
    HV_S2R_EXTOFF_STEPS,
};

enum hv_s2r_extoff_answer {
    HV_S2R_EXTOFF_DONE,
    HV_S2R_EXTOFF_NOT_DONE, /* 2, 3 */
    HV_S2R_EXTOFF_GONE,     /* 1, 4 */
};

enum hv_s2r_extoff_end {
    HV_S2R_EXTOFF_LEFT,        /* not asked for, or 2 */
    HV_S2R_EXTOFF_NOT_RUNNING, /* nothing to do: its CPU is stopped or off */
    HV_S2R_EXTOFF_ALREADY,     /* nothing to do: its pipes are off */
    HV_S2R_EXTOFF_OFF,         /* the firmware stopped, its pipes off */
    HV_S2R_EXTOFF_STILL_ON,    /* 10 */
    HV_S2R_EXTOFF_LOST,        /* 1, 4 */
};

struct hv_s2r_extoff_ops {
    void *ctx;
    bool (*running)(void *ctx, unsigned int port); /* 6 */
    /* The port's pipes that are on, after at most @wait_us of waiting for them to go off. */
    uint32_t (*pipes)(void *ctx, unsigned int port, uint32_t wait_us);
    enum hv_s2r_extoff_answer (*step)(void *ctx, unsigned int port, enum hv_s2r_extoff_step step);
    /* For the log: @step's answer, and the pipes that are on after it. */
    void (*note)(void *ctx, unsigned int port, enum hv_s2r_extoff_step step,
                 enum hv_s2r_extoff_answer answer, uint32_t pipes);
};

struct hv_s2r_extoff_result {
    enum hv_s2r_extoff_end end[HV_S2R_EXTOFF_PORTS];
    /* The step after which the port's pipes were first seen off; HV_S2R_EXTOFF_STEPS: none. */
    enum hv_s2r_extoff_step off_after[HV_S2R_EXTOFF_PORTS];
};

/* The line's value: a 0 or a 1 for each port.  False, and none to stop, for anything else. */
bool hv_s2r_extoff_parse(const char *val, bool stop[HV_S2R_EXTOFF_PORTS]);

/* The ports to @stop, one after the other. */
void hv_s2r_extoff_run(struct hv_s2r_extoff_result *r, const struct hv_s2r_extoff_ops *ops,
                       const bool stop[HV_S2R_EXTOFF_PORTS]);

/* The platform's part (hv_s2r_extoff_t8142.c): payload.c's line, and its place in the boot. */
void hv_s2r_extoff_set(const char *val);
void hv_s2r_extoff_boot(void);

#endif
