/* SPDX-License-Identifier: MIT */
/*
 * The M5's (T8142) external display coprocessors, DISPEXT0 and DISPEXT1, at a sleep of the SoC:
 * their firmware stopped cold and their power words lowered, and the words given back at the
 * wake.  The Linux sleep driver's sleep_display_off() and sleep_dispext_restore()
 * (drivers/soc/apple/sleep.c, GPL-2.0-only OR MIT), which takes a J815 through a deep sleep and
 * back, for its external displays only: the internal one (DISP) is the guest's display driver's.
 *
 * Under Windows the ports belong to the guest's external display driver.  It votes for a sleep
 * only once it has stopped using a port (holds it), and gives the vote back before it uses one
 * again; aura stops the firmware here, as the Linux driver does, because a commit over a running
 * coprocessor resets the SoC under it.  The firmware is not started again: after a wake the
 * guest's driver finds its run bit clear and gives the port up until a reboot, as Linux does.
 *
 * The caller's order (hv_s2r_soc.c): after every step that refuses without lowering anything,
 * right before the SEP is told (the Linux driver's: displays, the coprocessors' check, the
 * enclave), with every other core held and interrupts masked:
 *
 *     hv_s2r_t8142_dispext_down()       may refuse; then hv_s2r_t8142_dispext_back() at once
 *       the SEP told; a refusal there gives the words back too
 *   -- the sleep --
 *     hv_s2r_t8142_dispext_back()       before hv_s2r_t8142_finish(), before any core runs the
 *                                       guest
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. A read of a coprocessor's own registers below full power can stall the bus, and nothing
 *     here can take an SError.  The run bit (ASC CPU_CONTROL) is read only while the port's CPU
 *     word reads full power (ACTUAL 0xf), and read again after the ADMA's lowering, right
 *     before the stop.  A port below full power is lowered without the stop: its firmware is
 *     already idled by the hardware.
 *  2. A word that reads idle can still have a target of on: these words are under AUTO_ENABLE.
 *     So all three words of a port are lowered whatever they read, as the Linux driver does,
 *     and each is saved first.
 *  3. A word that was off is given back off: only a word whose saved target was on is
 *     restored, parents first (SYS, FE, CPU), through ps_restore().
 *  4. The ADMA is a child of the port's SYS word.  It goes down first, and comes back only once
 *     SYS reads on again; under a SYS that did not come back it is left (that SYS is counted).
 *  5. The CPU word does not go off.  The commit would reset the SoC over a live coprocessor, so
 *     this is a refusal, as in the Linux driver: the words are given back at once and the
 *     caller backs off (HV_S2R_SOC_DISPEXT).  The firmware stays stopped: the guest's driver
 *     finds it so when it takes its vote back.  Only the CPU word is waited for, as in Linux.
 *  6. A word that does not come back is counted (@late), and the caller counts it as a domain
 *     that did not come back (no further sleeps this boot).  The guest's driver reads the run
 *     bit at its release; under a CPU word that stayed off that read can stall the guest's bus,
 *     which is why the sleeps stop.
 *  7. The write-disable bit of a port's DART power word makes the PMGR drop writes to it.  It is
 *     cleared, and left so, as prepare() leaves its own.
 *  8. A port whose node or window the ADT does not have, or whose CPU word the ADT does not give
 *     as this table's, is neither lowered nor stopped: the caller leaves it out of @ports and
 *     the query keeps blocking on it.  Its window failing does not turn winsleep=5 off for the
 *     other steps.
 *  9. back() after a down() that lowered nothing, after one that refused, or twice: it gives
 *     back only what is marked lowered and clears the marks, so it does nothing the second
 *     time.
 * 10. The order: DISPEXT0, then DISPEXT1.  DISP is the guest driver's, long before.  T8142 has
 *     no pmc-dcp word (the Linux T8142 tree has none), so no count of the DCPs powered is
 *     written.
 * 11. A port's firmware takes its own pipes (blend, timing, compression) down when its driver
 *     powers it down; lowering the three words does not take them.  One left running without
 *     that keeps them on, and the commit then hangs until the watchdog resets the Mac (seen on
 *     a J815 under Linux with 12 of them on).  The words are the firmware's: they are only read
 *     here, before anything is lowered, and one that is on is a refusal like 5, as in the Linux
 *     driver's sleep_disp_fw_children_check().  Both ports are looked at, asked for or not (8).
 * 12. The internal display's CPU word (DISP_CPU) is on.  The sleep engine waits for it with no
 *     timeout, and the commit's own display step leaves a running one alone.  It is the guest's
 *     display driver's and the query blocks on it, but this is the last look: a refusal like 5.
 */

#ifndef HV_S2R_T8142_DISPEXT_H
#define HV_S2R_T8142_DISPEXT_H

#include "hv_s2r_t8142.h"

#define HV_S2R_T8142_DISPEXT_PORTS 2
#define HV_S2R_T8142_DISPEXT_PIPES 7 /* 11: a port's domains that are its firmware's */

/*
 * Each port's ASC: /arm-io/dcpext<n> reg[0], whose CPU_CONTROL this file reads and writes.  For
 * the caller to compare with the ADT, one port at a time (8).
 */
extern const struct hv_s2r_t8142_window hv_s2r_t8142_dispext_windows[HV_S2R_T8142_DISPEXT_PORTS];

/* The address of the port's CPU power word, or 0 for no such port (8). */
uint64_t hv_s2r_t8142_dispext_cpu_word(unsigned int port);

/* 11: the ports' domains that are on now, as @pipes below.  Reads the PMGR only. */
uint32_t hv_s2r_t8142_dispext_pipes(const struct hv_s2r_t8142_io *io);

struct hv_s2r_t8142_dispext {
    /* what back() has to undo */
    uint32_t lowered;      /* ports whose three words were lowered */
    uint32_t adma_lowered; /* ports whose ADMA was lowered */

    /* as the machine had it: CPU, FE, SYS */
    uint32_t saved[HV_S2R_T8142_DISPEXT_PORTS][3];
    uint32_t adma[HV_S2R_T8142_DISPEXT_PORTS];

    /* for the caller's log */
    uint32_t stopped;    /* ports whose firmware ran and was stopped */
    uint32_t wr_dis;     /* ports whose DART write-disable bit was set (7) */
    uint32_t adma_stuck; /* ports whose ADMA did not go off */
    uint32_t stuck;      /* ports whose CPU word did not go off (5) */
    uint32_t pipes;      /* 11: domains still on, 8 bits by port, in the table's order */
    uint32_t disp_on;    /* 12: DISP_CPU's actual state */
    uint32_t late;       /* words that did not come back (6) */
    uint64_t late_pa;    /* the first of them */
};

/*
 * Lowers the ports in @ports (bits by port).  0, or -1 when a CPU word stayed on (5) or, with
 * nothing lowered, when a port's firmware left its pipes on (11).
 */
int hv_s2r_t8142_dispext_down(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io,
                              uint32_t ports);
void hv_s2r_t8142_dispext_back(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io);

/*
 * One port's words lowered and given back at once, awake: hv_s2r_extoff.h's last step, for a port
 * whose firmware was stopped with its pipes on.  @d->pipes: those still on while the words were
 * down.  0, or -1 when its CPU word did not go off or a word did not come back.  A port not in
 * the table is not allowed.
 */
#define HV_S2R_T8142_DISPEXT_CYCLE_US 1000000 /* for the pipes to go off: Linux's hold */
int hv_s2r_t8142_dispext_cycle(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io,
                               unsigned int port);

#endif
