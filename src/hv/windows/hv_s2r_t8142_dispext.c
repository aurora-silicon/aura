/* SPDX-License-Identifier: MIT */
/*
 * T8142's external display coprocessors at a sleep of the SoC.  See hv_s2r_t8142_dispext.h for
 * the order and for what can go wrong here.
 *
 * Words, order and register use are those of the Linux sleep driver's T8142 profile
 * (drivers/soc/apple/sleep.c, GPL-2.0-only OR MIT: ps.disp, disp_wr_dis, disp_adma).
 */

#include "hv_s2r_t8142_dispext.h"
#include "hv_s2r_t8142_ps.h"

#define ASC_CPU_CONTROL     0x44
#define ASC_CPU_CONTROL_RUN BIT32(4)
#define PS_FULL             0xfU
#define PS_DISP_CPU         0x10000

/* clang-format off */
const struct hv_s2r_t8142_window hv_s2r_t8142_dispext_windows[HV_S2R_T8142_DISPEXT_PORTS] = {
    {"/arm-io/dcpext0", 0, 0x506e00000ULL, ASC_CPU_CONTROL, 0x4},
    {"/arm-io/dcpext1", 0, 0x3aae00000ULL, ASC_CPU_CONTROL, 0x4},
};

/* DISPEXT0, then DISPEXT1 (10). */
static const struct {
    uint32_t word[3]; /* CPU, FE, SYS */
    uint32_t adma;    /* a child of SYS (4) */
    uint32_t wr_dis;  /* the port's DART write-disable register and bit (7) */
    uint32_t wr_dis_bit;
    uint32_t pipe[HV_S2R_T8142_DISPEXT_PIPES]; /* 11: DBE, DPEXT, GP0, GP1, GPL, PPP, DSC */
} ports[HV_S2R_T8142_DISPEXT_PORTS] = {
    {{0x428, 0x418, 0x308}, 0x420, 0x17fe8, 15,
     {0x528, 0x530, 0x538, 0x540, 0x548, 0x550, 0x570}},
    {{0x3b8, 0x3a8, 0x2b8}, 0x3b0, 0x17fec, 31,
     {0x4a8, 0x4b0, 0x4b8, 0x4c0, 0x4c8, 0x4d0, 0x558}},
};
/* clang-format on */

uint64_t hv_s2r_t8142_dispext_cpu_word(unsigned int port)
{
    return port < HV_S2R_T8142_DISPEXT_PORTS ? PS_BASE + ports[port].word[0] : 0;
}

static uint64_t asc_control(unsigned int j)
{
    return hv_s2r_t8142_dispext_windows[j].reg_base + hv_s2r_t8142_dispext_windows[j].offset;
}

/* 1: the run bit, read only at full power. */
static int asc_running(const struct hv_s2r_t8142_io *io, unsigned int j)
{
    return PS_ACTUAL(rd(io, PS_BASE + ports[j].word[0])) == PS_FULL &&
           (rd(io, asc_control(j)) & ASC_CPU_CONTROL_RUN);
}

uint32_t hv_s2r_t8142_dispext_pipes(const struct hv_s2r_t8142_io *io)
{
    uint32_t on = 0;

    for (unsigned int j = 0; j < HV_S2R_T8142_DISPEXT_PORTS; j++)
        for (unsigned int k = 0; k < HV_S2R_T8142_DISPEXT_PIPES; k++)
            if (PS_ACTUAL(rd(io, PS_BASE + ports[j].pipe[k])))
                on |= BIT32(8 * j + k);
    return on;
}

/* @d is all zero but for the looks taken before. */
static int lower_ports(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io,
                       uint32_t want)
{
    for (unsigned int j = 0; j < HV_S2R_T8142_DISPEXT_PORTS; j++) {
        uint32_t val;

        if (!(want & BIT32(j)))
            continue;
        /* 2: all three saved before anything is written */
        for (unsigned int k = 0; k < 3; k++)
            d->saved[j][k] = rd(io, PS_BASE + ports[j].word[k]);
        d->lowered |= BIT32(j);

        /* 7 */
        val = rd(io, PS_BASE + ports[j].wr_dis);
        if (val & BIT32(ports[j].wr_dis_bit)) {
            wr(io, PS_BASE + ports[j].wr_dis, val & ~BIT32(ports[j].wr_dis_bit));
            d->wr_dis |= BIT32(j);
        }

        /* 4: the ADMA first */
        d->adma[j] = rd(io, PS_BASE + ports[j].adma);
        if (PS_ACTUAL(d->adma[j])) {
            ps_lower(io, PS_BASE + ports[j].adma);
            d->adma_lowered |= BIT32(j);
            if (wait_for(io, PS_BASE + ports[j].adma, PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
                d->adma_stuck |= BIT32(j);
        }

        /* 1: looked at again here, after the ADMA */
        if (asc_running(io, j)) {
            wr(io, asc_control(j), 0);
            wr(io, asc_control(j), 0);
            d->stopped |= BIT32(j);
        }

        /* 2: whatever they read */
        for (unsigned int k = 0; k < 3; k++)
            ps_lower(io, PS_BASE + ports[j].word[k]);
    }

    /* 5: the CPU words only */
    for (unsigned int j = 0; j < HV_S2R_T8142_DISPEXT_PORTS; j++)
        if ((d->lowered & BIT32(j)) &&
            wait_for(io, PS_BASE + ports[j].word[0], PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
            d->stuck |= BIT32(j);

    return d->stuck ? -1 : 0;
}

int hv_s2r_t8142_dispext_down(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io,
                              uint32_t want)
{
    *d = (struct hv_s2r_t8142_dispext){0};

    /* 11: before anything is lowered */
    d->pipes = hv_s2r_t8142_dispext_pipes(io);
    d->disp_on = PS_ACTUAL(rd(io, PS_BASE + PS_DISP_CPU)); /* 12 */
    if (d->pipes || d->disp_on)
        return -1;

    return lower_ports(d, io, want);
}

static void back(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io, uint64_t pa,
                 uint32_t saved)
{
    if (ps_restore(io, pa, saved) && !d->late++)
        d->late_pa = pa;
}

void hv_s2r_t8142_dispext_back(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io)
{
    for (unsigned int j = 0; j < HV_S2R_T8142_DISPEXT_PORTS; j++) {
        if (!(d->lowered & BIT32(j)))
            continue;
        /* 3: parents first, and only what was on */
        for (unsigned int k = 3; k-- > 0;)
            if (d->saved[j][k] & PS_TARGET)
                back(d, io, PS_BASE + ports[j].word[k], d->saved[j][k]);
    }
    d->lowered = 0;

    /* 4 */
    for (unsigned int j = 0; j < HV_S2R_T8142_DISPEXT_PORTS; j++) {
        if (!(d->adma_lowered & BIT32(j)))
            continue;
        if (PS_ACTUAL(rd(io, PS_BASE + ports[j].word[2])))
            back(d, io, PS_BASE + ports[j].adma, d->adma[j]);
    }
    d->adma_lowered = 0;
}

int hv_s2r_t8142_dispext_cycle(struct hv_s2r_t8142_dispext *d, const struct hv_s2r_t8142_io *io,
                               unsigned int port)
{
    int ret;

    *d = (struct hv_s2r_t8142_dispext){0};
    ret = lower_ports(d, io, BIT32(port));
    for (uint32_t us = 0;; us += 1000) {
        d->pipes = hv_s2r_t8142_dispext_pipes(io) & 0xffU << (8 * port);
        if (!d->pipes || us >= HV_S2R_T8142_DISPEXT_CYCLE_US)
            break;
        io->delay_us(io->ctx, 1000);
    }
    hv_s2r_t8142_dispext_back(d, io);
    return ret || d->late ? -1 : 0;
}
