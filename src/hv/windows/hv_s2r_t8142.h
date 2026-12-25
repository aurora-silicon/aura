/* SPDX-License-Identifier: MIT */
/*
 * The M5's (T8142) side of a sleep of the SoC: what has to be stepped down right before the
 * commit, and what has to be put back after the reset, before anything else runs.
 *
 * This is the memory controller, the clock slots, the clusters, the CPU power manager's votes and
 * the power-state words.  It follows the Linux sleep driver that takes a J815 through a deep
 * sleep and back (drivers/soc/apple/sleep.c, GPL-2.0-only OR MIT), step for step and in its
 * order.  The values put back are the ones this machine had a moment before, never constants.
 *
 * It commits nothing.  The caller has every other core stopped, on its way off (hv_s2r_cpu.h),
 * interrupts masked and the coprocessors stopped; the commit, the wake sources, the watchdog, the
 * PMU alarm and PCIe are not here.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. An address that does not answer stalls the bus for good, and no watchdog message comes out
 *     of that.  The memory slices' power words did that on a J815, reads included, and so did the
 *     clusters' ACC words.  Both, and every power word the ADT keeps from the OS, are in no list
 *     here, and the test fails on any access outside hv_s2r_t8142_windows[].
 *  2. The addresses are this SoC's.  Each window names the ADT node and register range it lies
 *     in; the caller compares them with the machine's ADT and refuses the sleep if one differs.
 *  3. A word is lost in the sleep and not put back.  It shows up much later, as a slow or hanging
 *     machine.  The test sleeps a simulated SoC, throws away everything behind these windows and
 *     compares it with what was there before.  What the hardware loses beyond the windows stays
 *     invisible to that test.
 *  4. The order is wrong: a cluster or a clock goes before the memory side is down, or the memory
 *     side is raised on clocks that are not back.  The test checks the order of the first and last
 *     access to each block, both ways.
 *  5. A power domain that was off at the commit is switched on at the wake.  Its driver does not
 *     expect that, and a coprocessor without firmware may start.  Only words with a target other
 *     than off are raised, and never with the bit that keeps a device disabled.
 *  6. A domain does not come up, because its parent comes later in the list or because it is
 *     broken.  Every wait has an end; the domain is tried again after the others, and what is
 *     left is counted for the caller's log.  A wake is never given up halfway.
 *  7. The save area is read after the reset.  It is the caller's to keep in memory that the sleep
 *     preserves and to clean from the caches.  Nothing here keeps state of its own.
 *  8. The sleep does not happen after all (a wake source fires at once).  Putting everything back
 *     is also right then: each step writes the value the word had, whether it was lost or not.
 *
 * Register access goes through hv_s2r_t8142_io, so that the host test can stand in for the
 * hardware.  Kept free of other aura headers for the same reason.
 */

#ifndef HV_S2R_T8142_H
#define HV_S2R_T8142_H

#include <stddef.h>
#include <stdint.h>

/* Writes must reach the device before the next access is made, in program order. */
struct hv_s2r_t8142_io {
    uint32_t (*r32)(void *ctx, uint64_t pa);
    void (*w32)(void *ctx, uint64_t pa, uint32_t val);
    uint64_t (*r64)(void *ctx, uint64_t pa);
    void (*w64)(void *ctx, uint64_t pa, uint64_t val);
    void (*delay_us)(void *ctx, uint32_t us);
    void *ctx;
};

/* A range used here, and where the ADT has it: node's reg[idx] starts at reg_base. */
struct hv_s2r_t8142_window {
    const char *node;
    int idx;
    uint64_t reg_base;
    uint32_t offset;
    uint32_t size;
};

extern const struct hv_s2r_t8142_window hv_s2r_t8142_windows[];
extern const size_t hv_s2r_t8142_window_count;

#define HV_S2R_T8142_PS_WORDS     156
#define HV_S2R_T8142_PS_AON_WORDS 94
#define HV_S2R_T8142_AMCC         4
#define HV_S2R_T8142_SOCNI        6
#define HV_S2R_T8142_SOCNI_WORDS  30
#define HV_S2R_T8142_MCC          8
#define HV_S2R_T8142_MCC_WORDS    65
#define HV_S2R_T8142_CLK_SLOTS    126

struct hv_s2r_t8142 {
    /* what the machine had before the first step */
    uint32_t atc0[3];
    uint64_t amcc[HV_S2R_T8142_AMCC];
    uint64_t amcc_cfg[HV_S2R_T8142_AMCC][3];
    uint32_t amcc_ctl[HV_S2R_T8142_AMCC];
    uint32_t socni[HV_S2R_T8142_SOCNI][HV_S2R_T8142_SOCNI_WORDS];
    uint32_t mcc[HV_S2R_T8142_MCC][HV_S2R_T8142_MCC_WORDS];
    uint32_t mem_clk;
    uint32_t clk[HV_S2R_T8142_CLK_SLOTS][2];
    /* the power words as the commit finds them, and as the wake does */
    uint32_t ps[HV_S2R_T8142_PS_WORDS];
    uint32_t ps_aon[HV_S2R_T8142_PS_AON_WORDS];
    uint32_t ps_woke[HV_S2R_T8142_PS_WORDS];
    uint32_t ps_aon_woke[HV_S2R_T8142_PS_AON_WORDS];

    /* for the caller's log */
    uint32_t still_on;     /* on the way down: blocks that should be off and are not, by bit */
    uint32_t clk_unsteady; /* clock slots that changed while they were read */
    uint32_t cluster_late; /* bit per cluster that stayed busy after it was switched on */
    uint32_t ps_rewoken;   /* power domains put back */
    uint32_t ps_late;      /* of those, how many did not reach their state */
    uint64_t late_pa;      /* the first of them, 0 for none */
    uint32_t cfg_lost;     /* bit per memory plane whose third setting came back different */
};

/* Enable the E and P cluster power-gate wake bits (Linux apple-cluster-pwrgate.c). */
void hv_s2r_t8142_pwrgate_enable(const struct hv_s2r_t8142_io *io);

/*
 * Down, in this order, with the caller's own steps between them.  Each wants its predecessor done.
 *   usb:    USB-C port 0's power, after the last use of the port.
 *   memory: the memory controller's extras and the clock slots; memory itself keeps working.
 *   power:  the cluster switches and the early wake-up, then the power words are recorded.  The
 *           boot core has to commit and stop within about 30 ms of this.
 */
void hv_s2r_t8142_usb_down(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_memory_down(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_power_down(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io);

/* Where in the power manager a word is, for a log: the offset in its bank, @aon the always-on one.
 */
uint32_t hv_s2r_t8142_ps_offset(uint64_t pa, int *aon);

/* Back, all of it.  Needs all three above to have run on @s. */
void hv_s2r_t8142_up(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io);

#endif
