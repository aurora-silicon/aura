/* SPDX-License-Identifier: MIT */

#include "adt.h"
#include "aic.h"
#include "aic_regs.h"
#include "hv.h"
#include "uartproxy.h"
#include "utils.h"

#define IRQTRACE_IRQ BIT(0)

static u32 trace_hw_num[AIC_MAX_DIES][AIC_MAX_HW_NUM / 32];

static void emit_irqtrace(u16 die, u16 type, u16 num)
{
    struct hv_evt_irqtrace evt = {
        .flags = IRQTRACE_IRQ,
        .type = type,
        .num = die * aic->max_irq + num,
    };

    hv_wdt_suspend();
    uartproxy_send_event(EVT_IRQTRACE, &evt, sizeof(evt));
    hv_wdt_resume();
}

static bool trace_aic_event(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    if (!hv_pa_rw(ctx, addr, val, write, width))
        return false;

    if (!aic || addr != (aic->base + aic->regs.event) || write || width != 2) {
        return true;
    }

    u16 die = FIELD_GET(AIC_EVENT_DIE, *val);
    u16 type = FIELD_GET(AIC_EVENT_TYPE, *val);
    u16 num = FIELD_GET(AIC_EVENT_NUM, *val);

    if (die >= AIC_MAX_DIES || die >= aic->nr_die || num >= AIC_MAX_HW_NUM || num >= aic->max_irq)
        return true;

    switch (type) {
        case AIC_EVENT_TYPE_HW:
            if (trace_hw_num[die][num / 32] & BIT(num & 31)) {
                emit_irqtrace(die, type, num);
            }
            break;
        default:
            // ignore
            break;
    }

    return true;
}

bool hv_trace_irq(u32 type, u32 num, u32 count, u32 flags)
{
    dprintf("HV: hv_trace_irq type: %u start: %u num: %u flags: 0x%x\n", type, num, count, flags);
    if (!aic) {
        printf("HV: AIC not initialized\n");
        return false;
    }

    if (type == AIC_EVENT_TYPE_HW) {
        u32 max_dies = min(aic->nr_die, (u32)AIC_MAX_DIES);
        u32 max_irqs = min(aic->max_irq, (u32)AIC_MAX_HW_NUM);
        if (!max_dies || !max_irqs) {
            printf("HV: invalid AIC geometry: dies=%u max_irq=%u\n", aic->nr_die, aic->max_irq);
            return false;
        }
        u64 total = (u64)max_dies * max_irqs;
        if ((u64)num >= total || (u64)count > total - num) {
            printf("HV: invalid IRQ range: (%u, +%u)\n", num, count);
            return false;
        }
        for (u32 i = 0; i < count; i++) {
            u32 flat = num + i;
            u32 die = flat / max_irqs;
            u32 irq = flat % max_irqs;
            switch (flags) {
                case IRQTRACE_IRQ:
                    trace_hw_num[die][irq / 32] |= BIT(irq & 31);
                    break;
                default:
                    trace_hw_num[die][irq / 32] &= ~(BIT(irq & 31));
                    break;
            }
        }
    } else {
        printf("HV: not handling AIC event type: 0x%02x num: %u\n", type, num);
        return false;
    }

    static bool hooked = false;

    if (!hooked) {
        hv_map_hook(aic->base, trace_aic_event, aic->regs.reg_size);
        hooked = true;
    }

    return true;
}
