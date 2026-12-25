/* SPDX-License-Identifier: MIT */

#include "hv_s2r_aic.h"

#define AIC_EVENT_TYPE(e) (((e) >> 16) & 0xff)

static uint32_t rd(const struct hv_s2r_t8142_io *io, uint64_t pa)
{
    return io->r32(io->ctx, pa);
}

static void wr(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t val)
{
    io->w32(io->ctx, pa, val);
}

static uint32_t words(const struct hv_s2r_aic_layout *l)
{
    return (l->nr_irq + 31) / 32;
}

/* A block of @size bytes at @off has to be inside a die's stride, starting at irq_cfg. */
static int inside(const struct hv_s2r_aic_layout *l, uint32_t off, uint32_t size)
{
    return !(off & 3) && off >= l->irq_cfg &&
           (uint64_t)off + size <= (uint64_t)l->irq_cfg + l->die_stride;
}

static int layout_ok(const struct hv_s2r_aic_layout *l)
{
    uint32_t block;

    if (l->version != 3 || !l->base || (l->base & 3))
        return 0;
    if (!l->nr_die || l->nr_die > HV_S2R_AIC_MAX_DIES)
        return 0;
    if (!l->max_irq || l->max_irq > HV_S2R_AIC_MAX_IRQ || (l->max_irq & 31))
        return 0;
    if (!l->nr_irq || l->nr_irq > l->max_irq)
        return 0;
    if (!l->event || (l->event & 3) || (l->irq_cfg & 3))
        return 0;
    /* a die is its configuration words and five blocks of bits: sw, sw, mask, mask, state */
    block = l->max_irq / 8;
    if ((uint64_t)l->die_stride < 4ull * l->max_irq + 5ull * block)
        return 0;
    if ((uint64_t)l->irq_cfg + (uint64_t)l->nr_die * l->die_stride > 0x100000000ull)
        return 0;
    return inside(l, l->irq_cfg, 4 * l->max_irq) && inside(l, l->sw_set, block) &&
           inside(l, l->sw_clr, block) && inside(l, l->mask_set, block) &&
           inside(l, l->mask_clr, block);
}

static uint64_t at(const struct hv_s2r_aic *a, uint32_t die, uint32_t block, uint32_t i)
{
    return a->l.base + block + (uint64_t)die * a->l.die_stride + 4ull * i;
}

int hv_s2r_aic_save(struct hv_s2r_aic *a, const struct hv_s2r_t8142_io *io,
                    const struct hv_s2r_aic_layout *l, uint32_t *cfg, uint32_t cfg_words)
{
    a->saved = 0;
    if (!layout_ok(l))
        return HV_S2R_AIC_BAD_LAYOUT;
    if (!cfg || cfg_words < l->nr_die * l->nr_irq)
        return HV_S2R_AIC_NO_ROOM;

    a->l = *l;
    a->cfg = cfg;
    a->sw_lost = a->taken = a->restored = 0;

    a->config = rd(io, l->base + HV_S2R_AIC_CONFIG);
    a->timeout = rd(io, l->base + HV_S2R_AIC_TIMEOUT);
    a->cluster_prio = rd(io, l->base + HV_S2R_AIC_CLUSTER_PRIO);

    for (uint32_t d = 0; d < l->nr_die; d++) {
        /* the masks first, then every line masked, then the words behind them */
        for (uint32_t w = 0; w < words(l); w++) {
            uint32_t sw = rd(io, at(a, d, l->sw_set, w));

            a->mask[d][w] = rd(io, at(a, d, l->mask_set, w));
            wr(io, at(a, d, l->mask_set, w), ~0u);
            if (w == words(l) - 1 && (l->nr_irq & 31))
                sw &= (1u << (l->nr_irq & 31)) - 1;
            a->sw_lost += __builtin_popcount(sw);
        }
        for (uint32_t i = 0; i < l->nr_irq; i++)
            cfg[d * l->nr_irq + i] = rd(io, at(a, d, l->irq_cfg, i));
    }
    a->saved = 1;
    return HV_S2R_AIC_OK;
}

uint32_t hv_s2r_aic_take(struct hv_s2r_aic *a, const struct hv_s2r_t8142_io *io, uint32_t max)
{
    uint32_t n = 0;

    if (!a->saved)
        return 0;
    while (n < max) {
        uint32_t e = rd(io, a->l.base + a->l.event);

        if (!AIC_EVENT_TYPE(e))
            break;
        n++;
    }
    a->taken += n;
    return n;
}

static void put(struct hv_s2r_aic *a, const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t val)
{
    if (rd(io, pa) == val)
        return;
    wr(io, pa, val);
    a->restored++;
}

void hv_s2r_aic_restore(struct hv_s2r_aic *a, const struct hv_s2r_t8142_io *io)
{
    const struct hv_s2r_aic_layout *l = &a->l;

    if (!a->saved)
        return;
    a->saved = 0;

    /* nothing fires while the lines are set up: everything masked, no software lines */
    for (uint32_t d = 0; d < l->nr_die; d++)
        for (uint32_t w = 0; w < words(l); w++) {
            wr(io, at(a, d, l->mask_set, w), ~0u);
            wr(io, at(a, d, l->sw_clr, w), ~0u);
        }

    /* delivery as a whole, the enable last */
    put(a, io, l->base + HV_S2R_AIC_TIMEOUT, a->timeout);
    put(a, io, l->base + HV_S2R_AIC_CLUSTER_PRIO, a->cluster_prio);
    put(a, io, l->base + HV_S2R_AIC_CONFIG, a->config);

    for (uint32_t d = 0; d < l->nr_die; d++)
        for (uint32_t i = 0; i < l->nr_irq; i++)
            put(a, io, at(a, d, l->irq_cfg, i), a->cfg[d * l->nr_irq + i]);

    /* and the lines Windows had unmasked, unmasked again */
    for (uint32_t d = 0; d < l->nr_die; d++)
        for (uint32_t w = 0; w < words(l); w++)
            if (~a->mask[d][w])
                wr(io, at(a, d, l->mask_clr, w), ~a->mask[d][w]);
}
