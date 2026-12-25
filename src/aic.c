/* SPDX-License-Identifier: MIT */

#include "aic.h"
#include "adt.h"
#include "aic_regs.h"
#include "assert.h"
#include "utils.h"

#define MASK_REG(x) (4 * ((x) >> 5))
#define MASK_BIT(x) BIT((x) & GENMASK(4, 0))

static const struct aic aic1 = {
    .version = 1,
    .nr_die = 1,
    .max_die = 1,
    .regs =
        {
            .reg_size = AIC_REG_SIZE,
            .event = AIC_EVENT,
            .tgt_cpu = AIC_TARGET_CPU,
            .sw_set = AIC_SW_SET,
            .sw_clr = AIC_SW_CLR,
            .mask_set = AIC_MASK_SET,
            .mask_clr = AIC_MASK_CLR,
        },
};

static const struct aic aic2 = {
    .version = 2,
    .regs =
        {
            .config = AIC2_IRQ_CFG,
        },
    .cap0_offset = AIC2_CAP0,
    .maxnumirq_offset = AIC2_MAXNUMIRQ,
};

static const struct aic aic3 = {
    .version = 3,
    /* These are dynamic on AIC3, and filled in from the DT */
    .cap0_offset = -1,
    .maxnumirq_offset = -1,
};

/*
 * The templates above are never published. Each attempt is built in a copy and, only once it
 * fully succeeds, stored in the slot readers are not using, so a failed reinitialization never
 * revokes or changes the descriptor other CPUs hold.
 * shortcut: a reader holding one pointer across two reinitializations sees its slot reused,
 * add a quiescence handshake if reinitialization ever runs with readers that long-lived.
 */
static struct aic aic_slots[2];
struct aic *aic;

static int aic23_init(struct aic *a, int version, int node, u64 reg_size)
{
    int ret = ADT_GETPROP(adt, node, "aic-iack-offset", &a->regs.event);
    if (ret < 0) {
        printf("AIC: failed to get property aic-iack-offset\n");
        return ret;
    }

    int32_t cap0_offset = a->cap0_offset;
    if (cap0_offset == -1) {
        ret = ADT_GETPROP(adt, node, "cap0-offset", &cap0_offset);
        if (ret < 0) {
            printf("AIC: failed to get property cap0-offset\n");
            return ret;
        }
    }

    int32_t maxnumirq_offset = a->maxnumirq_offset;
    if (maxnumirq_offset == -1) {
        ret = ADT_GETPROP(adt, node, "maxnumirq-offset", &maxnumirq_offset);
        if (ret < 0) {
            printf("AIC: failed to get property maxnumirq-offset\n");
            return ret;
        }
    }

    if ((a->regs.event & 3) || a->regs.event > reg_size || reg_size - a->regs.event < 4 ||
        cap0_offset < 0 || (cap0_offset & 3) || (u64)cap0_offset > reg_size ||
        reg_size - (u64)cap0_offset < 4 || maxnumirq_offset < 0 || (maxnumirq_offset & 3) ||
        (u64)maxnumirq_offset > reg_size || reg_size - (u64)maxnumirq_offset < 4) {
        printf("AIC: invalid register offsets: event=0x%lx cap0=0x%x maxnumirq=0x%x (size=0x%lx)\n",
               a->regs.event, cap0_offset, maxnumirq_offset, reg_size);
        return -1;
    }

    u32 cap0 = read32(a->base + cap0_offset);
    a->nr_die = FIELD_GET(AIC23_CAP0_LAST_DIE, cap0) + 1;
    a->nr_irq = FIELD_GET(AIC23_CAP0_NR_IRQ, cap0);

    u32 info3 = read32(a->base + maxnumirq_offset);
    a->max_die = FIELD_GET(AIC23_MAXNUMIRQ_MAX_DIE, info3);
    a->max_irq = FIELD_GET(AIC23_MAXNUMIRQ_MAX_IRQ, info3);

    if (a->nr_die > AIC_MAX_DIES) {
        printf("AIC: more dies than supported: %u\n", a->max_die);
        return -1;
    }

    if (!a->nr_irq || !a->max_irq) {
        printf("AIC: no IRQs: %u/%u\n", a->nr_irq, a->max_irq);
        return -1;
    }

    if (a->max_irq > AIC_MAX_HW_NUM) {
        printf("AIC: more IRQs than supported: %u\n", a->max_irq);
        return -1;
    }

    /*
     * This is dynamic on AIC3+, and already filled in on the AIC2 so the call failing is fine on
     * AIC2, but fatal on AIC3.
     */
    u32 config_base;
    if (ADT_GETPROP(adt, node, "extint-baseaddress", &config_base) > 0) {
        a->regs.config = config_base;
    }

    if (!a->regs.config) {
        printf("AIC: Could not find external interrupt config base\n");
        return -1;
    }

    const u64 start_off = a->regs.config;
    u64 off = start_off + sizeof(u32) * a->max_irq; /* IRQ_CFG */
    a->regs.sw_set = off;
    off += sizeof(u32) * (a->max_irq >> 5); /* SW_SET */
    a->regs.sw_clr = off;
    off += sizeof(u32) * (a->max_irq >> 5); /* SW_CLR */
    a->regs.mask_set = off;
    off += sizeof(u32) * (a->max_irq >> 5); /* MASK_SET */
    a->regs.mask_clr = off;
    off += sizeof(u32) * (a->max_irq >> 5); /* MASK_CLR */
    off += sizeof(u32) * (a->max_irq >> 5); /* HW_STATE */

    /* Fill in the strides dynamically if we can */
    if (ADT_GETPROP(adt, node, "extintrcfg-stride", &a->extintrcfg_stride) < 0)
        a->extintrcfg_stride = off - start_off;
    if (ADT_GETPROP(adt, node, "intmaskset-stride", &a->intmaskset_stride) < 0)
        a->intmaskset_stride = off - start_off;
    if (ADT_GETPROP(adt, node, "intmaskclear-stride", &a->intmaskclear_stride) < 0)
        a->intmaskclear_stride = off - start_off;

    a->regs.reg_size = a->regs.event + 4;

    printf("AIC: AIC%d with %u/%u dies, %u/%u IRQs, reg_size:%05lx, config:%05lx, "
           "extintrcfg_stride:%05x, intmaskset_stride:%05x, intmaskclear_stride:%05x\n",
           version, a->nr_die, a->max_die, a->nr_irq, a->max_irq, a->regs.reg_size, a->regs.config,
           a->extintrcfg_stride, a->intmaskset_stride, a->intmaskclear_stride);

    u32 ext_intr_config_len;
    const u8 *ext_intr_config = adt_getprop(adt, node, "aic-ext-intr-cfg", &ext_intr_config_len);

    if (ext_intr_config) {
        printf("AIC: Configuring %d external interrupts\n", ext_intr_config_len / 3);
        for (u32 i = 0; i < ext_intr_config_len; i += 3) {
            /*
             * The 12-bit field is an ADT interrupt number, which is flat across dies
             * (die * nr_irq + irq, as in the "interrupts" properties): T6050's lists IRQ 411
             * on die 1 as 0xdbb. The M1 Ultra's AIC2 names the die in the high nibble instead.
             */
            u16 flat = ext_intr_config[i] | ((ext_intr_config[i + 1] & 0xf) << 8);
            u8 die = (ext_intr_config[i + 1] >> 4) + flat / a->nr_irq;
            u16 irq = flat % a->nr_irq;
            u8 target = ext_intr_config[i + 2];
            assert(die < a->nr_die);
            assert(irq < a->nr_irq);
            mask32(a->base + a->regs.config + die * a->extintrcfg_stride + 4 * irq,
                   AIC23_IRQ_CFG_TARGET, FIELD_PREP(AIC23_IRQ_CFG_TARGET, target));
        }
    }

    return 0;
}

/* Returns whether this attempt made aic, and with it aic_ack(), usable. */
bool aic_init(void)
{
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/aic", path);
    struct aic cand;

    if (node < 0) {
        printf("AIC node not found!\n");
        return false;
    }

    if (adt_is_compatible(adt, node, "aic,1")) {
        cand = aic1;
    } else if (adt_is_compatible(adt, node, "aic,2")) {
        cand = aic2;
    } else if (adt_is_compatible(adt, node, "aic,3")) {
        cand = aic3;
    } else {
        printf("AIC: Error: Unsupported version\n");
        return false;
    }

    u64 reg_size = 0;
    if (adt_get_reg(adt, path, "reg", 0, &cand.base, &reg_size)) {
        printf("Failed to get AIC reg property!\n");
        return false;
    }

    printf("AIC: Version %d @ 0x%lx\n", cand.version, cand.base);
    if (cand.version == 1) {
        if (reg_size < AIC_EVENT + 4) {
            printf("AIC: register window too small: 0x%lx\n", reg_size);
            return false;
        }
        cand.nr_irq = FIELD_GET(AIC_INFO_NR_HW, read32(cand.base + AIC_INFO));
        cand.max_irq = AIC1_MAX_IRQ;
    } else if (aic23_init(&cand, cand.version, node, reg_size) < 0) {
        return false;
    }

    struct aic *slot = &aic_slots[aic == &aic_slots[0]];
    *slot = cand;
    sysop("dmb ish"); // the descriptor is visible before the pointer that publishes it
    *(struct aic *volatile *)&aic = slot;
    return true;
}

void aic_set_sw(int irq, bool active)
{
    u32 die = irq / aic->max_irq;
    irq = irq % aic->max_irq;
    if (active)
        write32(aic->base + aic->regs.sw_set + die * aic->intmaskset_stride + MASK_REG(irq),
                MASK_BIT(irq));
    else
        write32(aic->base + aic->regs.sw_clr + die * aic->intmaskclear_stride + MASK_REG(irq),
                MASK_BIT(irq));
}

void aic_write(u32 reg, u32 val)
{
    write32(aic->base + reg, val);
}

uint32_t aic_ack(void)
{
    return read32(aic->base + aic->regs.event);
}
