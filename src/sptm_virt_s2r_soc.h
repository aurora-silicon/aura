/* SPDX-License-Identifier: MIT */

#ifndef SPTM_VIRT_S2R_SOC_H
#define SPTM_VIRT_S2R_SOC_H

#include "types.h"

#define S2R_LINK_NODES      6 /* USB controller, DART and PHY of up to two hidden ports */
#define S2R_TRACE_BANKS     64
#define S2R_TRACE_MAX_PAGES 512
#define S2R_AMCC_WINDOWS    8
#define S2R_TIMER_OFF       0x4000 /* the S2R timer start in pmgr-aon-pst's 32 KiB */

struct s2r_trace_blk {
    u64 base, size;
    u64 declared_size; /* retained to reject inconsistent shared cluster apertures */
    const char *what;
};

struct s2r_blk {
    u64 base, size;
};

/* The SoC blocks the sleep path watches, all taken from the ADT. */
struct s2r_soc {
    /* The sleep is the S2R timer's start alone: trace the blocks, no per-core or domain rules. */
    bool timer_only;
    u64 stop_timer; /* its 32-bit start register; 1 starts it */
    /*
     * The sleep's wake is not known: the blocks are only traced and nothing commits a sleep. With
     * stop_timer (T6031) the trace stops before the S2R timer's start, as stop mode does.
     */
    bool passive;
    int n_trace;
    u32 trace_pages;
    struct s2r_trace_blk trace[S2R_TRACE_BANKS];
    struct s2r_blk soc_ps, cluster_ctl, pwrgate, cllt, nub_ap, aon, clkgen, soc_misc, aon_pst;
    struct s2r_blk aon_win[3]; /* always-on windows of no known use yet (passive only) */
    u64 pms_pmc[2];
    u64 nub_wake_status;
    /* Its status words: 8, or 9 on T6031. */
    u32 nub_wake_words;
    u64 amcc; /* 0 when the ADT names no AMCC */
    u32 amcc_planes;
    /* Each AMCC's whole window, for an mcc that names no amcc-reg-idx. */
    int n_amcc_win;
    struct s2r_blk amcc_win[S2R_AMCC_WINDOWS];
    int n_link;
    char link_paths[S2R_LINK_NODES][40];
    int n_skipped;
    const char *skipped[10]; /* traced blocks the ADT has no entry for */
};

/*
 * Fill *out from the ADT. The debug link is the USB port(s) of the PHYs whose phandles the host
 * hid from the guest. 0, or -1 with *missing naming the first piece the ADT lacks.
 * timer_only: the PMGR has no per-core self-disable block, and stop_timer marks the sleep.
 * passive: no sleep is committed; stop_timer, when found, is traced as "s2r-timer" to stop before
 * it. No commit register shares a page with /arm-io/wdt's.
 */
int s2r_soc_from_adt(const void *adt, const u32 *link_phys, int n_phys, struct s2r_soc *out,
                     const char **missing);

/*
 * Only the hidden USB ports' controller, DART and PHY, for an ADT that gives no sleep path: the
 * debug link's power domains can still be kept on. 0, or -1 if no port is found.
 */
int s2r_soc_link_only(const void *adt, const u32 *link_phys, int n_phys, struct s2r_soc *out);

#endif
