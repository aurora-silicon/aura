/* SPDX-License-Identifier: MIT */
/*
 * T8142's power-state words, as the parts of its sleep share them.  Only for hv_s2r_t8142*.c.
 * Register use is the Linux sleep driver's (drivers/soc/apple/sleep.c, GPL-2.0-only OR MIT).
 */

#ifndef HV_S2R_T8142_PS_H
#define HV_S2R_T8142_PS_H

#include "hv_s2r_t8142.h"

#define BIT32(n)    (1U << (n))
#define COUNT_OF(a) (sizeof(a) / sizeof((a)[0]))

#define PS_BASE     0x380700000ULL
#define PS_AON_BASE 0x388280000ULL

#define PS_AUTO_ENABLE    BIT32(28)
#define PS_AUTO_STATE     (0xfU << 24)
#define PS_PARENT_MISSING BIT32(11)
#define PS_DEV_DISABLE    BIT32(10)
#define PS_FLAGS          (0x3U << 8)
#define PS_ACTUAL(v)      (((v) >> 4) & 0xfU)
#define PS_ACTUAL_MASK    (0xfU << 4)
#define PS_TARGET         0xfU
#define PS_TIMEOUT_US     5000

static inline uint32_t rd(const struct hv_s2r_t8142_io *io, uint64_t pa)
{
    return io->r32(io->ctx, pa);
}

static inline void wr(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t val)
{
    io->w32(io->ctx, pa, val);
}

static inline void set_bits(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t bits)
{
    wr(io, pa, rd(io, pa) | bits);
}

/* 0 once (reg & mask) == want, -1 if that takes longer than us */
static inline int wait_for(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t mask,
                           uint32_t want, uint32_t us)
{
    for (;; us--) {
        if ((rd(io, pa) & mask) == want)
            return 0;
        if (!us)
            return -1;
        io->delay_us(io->ctx, 1);
    }
}

static inline void ps_lower(const struct hv_s2r_t8142_io *io, uint64_t pa)
{
    uint32_t val = rd(io, pa) & ~PS_PARENT_MISSING;

    if (val & PS_AUTO_ENABLE) {
        val &= ~(PS_AUTO_ENABLE | PS_FLAGS);
        wr(io, pa, val);
        /* Match Linux sleep_ps_lower: a non-AON domain idled under AUTO_ENABLE returns to
         * TARGET once AUTO_ENABLE is cleared; wait before forcing TARGET = 0. */
        if (pa < PS_AON_BASE && (val & PS_TARGET))
            (void)wait_for(io, pa, PS_ACTUAL_MASK, (val & PS_TARGET) << 4, PS_TIMEOUT_US);
    }
    wr(io, pa, (val & ~PS_TARGET) | PS_FLAGS);
}

/*
 * Back to what @saved asked for: the state first, AUTO once it is reached.  Never with the bit
 * that keeps the device off, and the state of AUTO stays the hardware's own.
 */
static inline int ps_restore(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t saved)
{
    uint32_t keep = saved & ~(PS_AUTO_ENABLE | PS_AUTO_STATE | PS_PARENT_MISSING | PS_DEV_DISABLE |
                              PS_FLAGS | PS_ACTUAL_MASK);
    int ret;

    keep |= rd(io, pa) & PS_AUTO_STATE;

    /* Idled by the hardware at the commit: it powers the device when somebody wants it. */
    if ((saved & PS_AUTO_ENABLE) && !PS_ACTUAL(saved)) {
        wr(io, pa, keep | PS_AUTO_ENABLE);
        return 0;
    }

    wr(io, pa, keep);
    ret = wait_for(io, pa, PS_ACTUAL_MASK, (saved & PS_TARGET) << 4, PS_TIMEOUT_US);
    if (saved & PS_AUTO_ENABLE)
        wr(io, pa, keep | PS_AUTO_ENABLE);

    return ret;
}

#endif
