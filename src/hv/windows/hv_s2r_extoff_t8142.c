/* SPDX-License-Identifier: MIT */
/*
 * The M5's external display coprocessors put to rest before Windows starts.  See
 * hv_s2r_extoff.h for the order and for what can go wrong here.
 *
 * The messages and the call are those of the Linux display driver for this Mac
 * (drivers/gpu/drm/apple: iomfb.h, iomfb.c, dcp.c, GPL-2.0-only OR MIT).
 */

#include "../../../build/build_cfg.h"

#include "hv_s2r_extoff.h"
#include "hv_s2r_t8142_dispext.h"
#include "string.h"

#include "../../adt.h"
#include "../../asc.h"
#include "../../dart.h"
#include "../../firmware.h"
#include "../../iodev.h"
#include "../../iova.h"
#include "../../memory.h"
#include "../../rtkit.h"
#include "../../soc.h"
#include "../../utils.h"

#define EXTOFF_WAIT_US  1000000 /* for the display service, a step: its start takes 31 ms */
#define EXTOFF_BOOT_US  2000000 /* for a power state of the RTKit handshake */
#define EXTOFF_QUIET_US 5000    /* 11: nothing sent for this long, as Linux waits */
#define EXTOFF_SERVE_US 100000  /* 11: at most */

/*
 * 8: the second 32 MiB from the DART's vm-base.  The boot loader's tables already have an L2
 * table there (dart_setup_pt_region()), with the firmware's own pages at most; the guest's
 * driver maps from the ninth on.
 */
#define EXTOFF_IOVA_START SZ_32M
#define EXTOFF_IOVA_END   (2UL * SZ_32M)

#define PS_TARGET_OF(v) ((v) & 0xf)
#define PS_ACTUAL_OF(v) (((v) >> 4) & 0xf)
#define PS_AUTO         BIT(28)

#define ASC_CPU_CONTROL_RUN BIT(4)

#define CACHE_LINE 64

#define REMOTE_ALLOC_ENDPOINT 0x2d
#define IOMFB_ENDPOINT        0x37

/* Linux's iomfb.h */
#define IOMFB_TYPE             GENMASK(3, 0)
#define IOMFB_TYPE_SET_SHMEM   0
#define IOMFB_TYPE_INITIALIZED 1
#define IOMFB_TYPE_MSG         2
#define IOMFB_SHMEM_FLAG       GENMASK(7, 4)
#define IOMFB_SHMEM_FLAG_VALUE 4
#define IOMFB_SHMEM_DVA        GENMASK(63, 16)
#define IOMFB_MSG_ACK          BIT(6)
#define IOMFB_MSG_CONTEXT      GENMASK(11, 8)
#define IOMFB_MSG_OFFSET       GENMASK(31, 16)
#define IOMFB_MSG_LENGTH       GENMASK(63, 32)
#define IOMFB_CONTEXT_CB       0 /* the firmware's calls, and the AP's while it answers one */
#define IOMFB_CONTEXT_CMD      2 /* the AP's other calls; both kinds start at the memory's start */
#define IOMFB_SHMEM_SIZE       0x100000
#define IOMFB_AREA_SIZE        0x8000
#define IOMFB_ALIGN            0x40

/* 13: calls of the AP's inside of each other.  The service's start has two. */
#define IOMFB_DEPTH 4

/* What the AP's link is released with, as Linux's idle-off and its suspend send it */
#define IOMFB_LINK_OFF_ARG 0xaaaa0000

/* Linux's answer for the temperature on a Mac without a battery, in tenths of a kelvin */
#define IOMFB_TEMPERATURE 3029

/* The port's bandwidth register in the display's part of the PMGR, by its agent's number */
#define BANDWIDTH_REG    4 /* of dispext's */
#define BANDWIDTH_BASE   0x20000
#define BANDWIDTH_STRIDE 0x4000

struct iomfb_header {
    char tag[4]; /* last character first */
    u32 in_len;
    u32 out_len;
} PACKED;

struct ext_port {
    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    rtkit_dev_t *rtk;
    bool live;                 /* between the handshake and the idle */
    struct rtkit_buffer shmem; /* the display service's */
    bool initialized;          /* it has taken that */
    u64 bandwidth;             /* 14 */
    u64 timeout;               /* of the step that calls the service */
    /* The AP's calls to it, the innermost last */
    struct {
        u32 context;
        bool answered;
    } call[IOMFB_DEPTH];
    unsigned int depth;  /* those without their answer */
    u32 end;             /* of their packets */
    unsigned int served; /* its calls that were answered */
    u32 last;            /* the number of its last one */
};

static bool extoff_stop[HV_S2R_EXTOFF_PORTS];
static struct ext_port ext[HV_S2R_EXTOFF_PORTS];

void hv_s2r_extoff_set(const char *val)
{
    if (!hv_s2r_extoff_parse(val, extoff_stop))
        printf("HV: extoff: not a 0 or a 1 for each of the two: left off\n");
}

static u32 ext_r32(void *ctx, u64 pa)
{
    UNUSED(ctx);
    return read32(pa);
}

static void ext_w32(void *ctx, u64 pa, u32 val)
{
    UNUSED(ctx);
    write32(pa, val);
}

static void ext_delay(void *ctx, u32 us)
{
    UNUSED(ctx);
    udelay(us);
}

/* For hv_s2r_t8142_dispext.c only: it writes the port's own words, never the pipes' (10). */
static const struct hv_s2r_t8142_io ext_io = {
    .r32 = ext_r32, .w32 = ext_w32, .delay_us = ext_delay};

static bool ext_running(void *ctx, unsigned int port)
{
    const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_dispext_windows[port];
    u32 cpu = read32(hv_s2r_t8142_dispext_cpu_word(port));

    UNUSED(ctx);
    /* 6: an idle domain that wakes for an access (AUTO) reads 4 at the least */
    if (PS_TARGET_OF(cpu) != 0xf ||
        !(PS_ACTUAL_OF(cpu) == 0xf || ((cpu & PS_AUTO) && PS_ACTUAL_OF(cpu) >= 4))) {
        printf("HV: extoff: dcpext%u: its CPU's power reads 0x%08x: nothing to do\n", port, cpu);
        return false;
    }
    u32 control = read32(w->reg_base + w->offset);
    printf("HV: extoff: dcpext%u: CPU power 0x%08x, control 0x%x, pipes 0x%02x\n", port, cpu,
           control, (hv_s2r_t8142_dispext_pipes(&ext_io) >> (8 * port)) & 0xff);
    return control & ASC_CPU_CONTROL_RUN;
}

static enum hv_s2r_extoff_answer ext_serve(struct ext_port *p, const bool *until, u64 timeout);

/*
 * A call of the AP's, with its answer's first word in @result.  The firmware calls back before
 * it answers.  A call that got no answer in time stays open, and the service is busy (3).
 */
static enum hv_s2r_extoff_answer ext_call(struct ext_port *p, u32 context, const char *tag,
                                          const u32 *in, u32 in_len, u32 out_len, u32 *result)
{
    struct iomfb_header header = {{tag[3], tag[2], tag[1], tag[0]}, in_len, out_len};
    u32 offset = p->depth ? p->end : 0, length = sizeof(header) + in_len + out_len;
    enum hv_s2r_extoff_answer ret;
    unsigned int nr = p->depth;

    if (nr >= IOMFB_DEPTH || length > IOMFB_AREA_SIZE - offset)
        return HV_S2R_EXTOFF_NOT_DONE;

    u8 *packet = p->shmem.bfr + offset;
    memcpy(packet, &header, sizeof(header));
    if (in)
        memcpy(packet + sizeof(header), in, in_len);
    else
        memset(packet + sizeof(header), 0, in_len);
    memset(packet + sizeof(header) + in_len, 0xff, out_len); /* no answer looks like one */
    dc_cvac_range(packet, length);
    sysop("dsb sy");

    struct rtkit_message msg = {
        .ep = IOMFB_ENDPOINT,
        .msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_MSG) | FIELD_PREP(IOMFB_MSG_CONTEXT, context) |
               FIELD_PREP(IOMFB_MSG_OFFSET, offset) | FIELD_PREP(IOMFB_MSG_LENGTH, length),
    };
    p->call[nr].context = context;
    p->call[nr].answered = false;
    p->end = offset + ALIGN_UP(length, IOMFB_ALIGN);
    p->depth = nr + 1;
    if (!rtkit_send(p->rtk, &msg))
        return HV_S2R_EXTOFF_NOT_DONE;
    ret = ext_serve(p, &p->call[nr].answered, p->timeout);
    if (ret != HV_S2R_EXTOFF_DONE) {
        printf("HV: extoff: %s, in %u others, was not answered; its last call was D%03u\n", tag, nr,
               p->last);
        return ret;
    }
    p->end = offset;
    if (result && out_len >= sizeof(*result)) {
        dc_ivac_range(packet, length);
        sysop("dsb sy");
        memcpy(result, packet + sizeof(header) + in_len, sizeof(*result));
    }
    return ret;
}

/* The calls Linux's driver makes while it answers @number, for firmware 27.2 */
static enum hv_s2r_extoff_answer ext_calls_for(struct ext_port *p, u32 number)
{
    static const struct {
        u16 number;
        char tag[5];
        u8 in_len, out_len;
        u32 in;
    } calls[] = {
        {0, "A035", 0, 4, 0},   {100, "A391", 0, 4, 0}, {206, "A136", 0, 4, 0},
        {120, "A390", 0, 0, 0}, {120, "A504", 0, 4, 0}, {120, "A103", 12, 8, 0},
        {120, "A027", 0, 0, 0}, {120, "A528", 4, 0, 1}, {120, "A035", 0, 4, 0},
        {120, "A000", 4, 4, 0}, {120, "A385", 0, 4, 0}, {120, "A525", 0, 4, 0},
    };
    enum hv_s2r_extoff_answer ret = HV_S2R_EXTOFF_DONE;

    for (unsigned int i = 0; i < ARRAY_SIZE(calls) && ret == HV_S2R_EXTOFF_DONE; i++)
        if (calls[i].number == number)
            ret = ext_call(p, IOMFB_CONTEXT_CB, calls[i].tag, calls[i].in ? &calls[i].in : NULL,
                           calls[i].in_len, calls[i].out_len, NULL);
    return ret;
}

/*
 * The answer to the firmware's call D<@number>, as Linux's driver for firmware 27.2 gives it
 * (iomfb_v27.c).  @out is zeroes, which is the answer to all others: nothing to say, or no.
 */
static void ext_answer_for(const struct ext_port *p, u32 number, const u8 *in, u32 in_len, u8 *out,
                           u32 out_len)
{
    /* "Yes": it is there, or it was done */
    static const u16 yes[] = {0,   1,   107, 108, 109, 110, 112, 120, 206,
                              207, 413, 414, 415, 552, 561, 563, 565, 567};
    static const char temperature[] = "Temperature";

    for (unsigned int i = 0; i < ARRAY_SIZE(yes); i++)
        if (number == yes[i] && out_len)
            out[0] = 1;
    if (number == 3 && out_len >= sizeof(p->bandwidth)) {
        memcpy(out, &p->bandwidth, sizeof(p->bandwidth));
    } else if (number == 124 && in_len >= 72 && out_len >= 4) {
        /* A setting by its name: the default it came with, after the name and their count */
        memcpy(out, in + 68, 4);
    } else if (number == 401 && in_len >= 4 + sizeof(temperature) && out_len >= 9 &&
               !memcmp(in + 4, temperature, sizeof(temperature))) {
        u32 value = IOMFB_TEMPERATURE;
        memcpy(out, &value, sizeof(value));
        out[8] = 1; /* there is one */
    }
}

/* 11, 13: a call of the firmware's, answered in its own context. */
static void ext_answer(struct ext_port *p, u64 msg)
{
    /* where the shared memory has the firmware's packets, by context (0: it sends none there) */
    static const u32 areas[] = {0x60000, 0x40000, 0, 0x40000, 0x68000, 0x48000, 0, 0x48000};
    u32 context = FIELD_GET(IOMFB_MSG_CONTEXT, msg);
    u32 offset = FIELD_GET(IOMFB_MSG_OFFSET, msg);
    u32 length = FIELD_GET(IOMFB_MSG_LENGTH, msg);
    struct iomfb_header call;

    if (context >= ARRAY_SIZE(areas) || !areas[context] || length < sizeof(call) ||
        offset >= IOMFB_AREA_SIZE || length > IOMFB_AREA_SIZE - offset) {
        printf("HV: extoff: a call that cannot be read: 0x%lx\n", msg);
        return;
    }

    u8 *packet = p->shmem.bfr + areas[context] + offset;
    u32 into = offset & (CACHE_LINE - 1);
    dc_ivac_range(packet - into, length + into); /* 12: from the start of a line */
    sysop("dsb sy");
    memcpy(&call, packet, sizeof(call));
    if ((u64)sizeof(call) + call.in_len + call.out_len > length || call.tag[3] != 'D') {
        printf("HV: extoff: a call that makes no sense: %u, %u of %u\n", call.in_len, call.out_len,
               length);
        return;
    }
    u32 number = (call.tag[2] - '0') * 100 + (call.tag[1] - '0') * 10 + (call.tag[0] - '0');

    p->last = number;
    if (context == IOMFB_CONTEXT_CB && ext_calls_for(p, number) != HV_S2R_EXTOFF_DONE) {
        printf("HV: extoff: its call D%03u is left without an answer\n", number);
        return;
    }
    if (call.out_len) {
        const u8 *in = packet + sizeof(call);
        u8 *out = packet + sizeof(call) + call.in_len;

        memset(out, 0, call.out_len);
        ext_answer_for(p, number, in, call.in_len, out, call.out_len);
        dc_cvac_range(out, call.out_len);
        sysop("dsb sy");
    }

    struct rtkit_message ack = {
        .ep = IOMFB_ENDPOINT,
        .msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_MSG) | FIELD_PREP(IOMFB_MSG_CONTEXT, context) |
               IOMFB_MSG_ACK,
    };
    if (rtkit_send(p->rtk, &ack))
        p->served++;
    else
        printf("HV: extoff: the answer to its call D%03u was not sent\n", number);
}

/* An answer to the AP: to its innermost call, and in that one's context. */
static bool ext_answered(struct ext_port *p, u32 context)
{
    if (!p->depth || p->call[p->depth - 1].context != context)
        return false;
    p->call[--p->depth].answered = true;
    return true;
}

static void ext_message(struct ext_port *p, const struct rtkit_message *msg)
{
    if (msg->ep == IOMFB_ENDPOINT && p->shmem.bfr) {
        switch (FIELD_GET(IOMFB_TYPE, msg->msg)) {
            case IOMFB_TYPE_INITIALIZED:
                p->initialized = true;
                return;
            case IOMFB_TYPE_MSG:
                if (!(msg->msg & IOMFB_MSG_ACK)) {
                    ext_answer(p, msg->msg);
                    return;
                }
                if (ext_answered(p, FIELD_GET(IOMFB_MSG_CONTEXT, msg->msg)))
                    return;
        }
    }
    printf("HV: extoff: left unanswered: 0x%lx for endpoint 0x%02x\n", msg->msg, msg->ep);
}

/*
 * Takes and answers what the firmware sends until @until is set, or without one until it has
 * been quiet for a while (11).  NOT_DONE: neither by @timeout.
 */
static enum hv_s2r_extoff_answer ext_serve(struct ext_port *p, const bool *until, u64 timeout)
{
    u64 quiet = timeout_calculate(EXTOFF_QUIET_US);
    struct rtkit_message msg;

    for (;;) {
        int ret = rtkit_recv(p->rtk, &msg);

        if (ret < 0)
            return HV_S2R_EXTOFF_GONE;
        if (ret) {
            ext_message(p, &msg);
            quiet = timeout_calculate(EXTOFF_QUIET_US);
        }
        if (until ? *until : timeout_expired(quiet))
            return HV_S2R_EXTOFF_DONE;
        if (timeout_expired(timeout))
            return HV_S2R_EXTOFF_NOT_DONE;
    }
}

static u32 ext_pipes(void *ctx, unsigned int port, u32 wait_us)
{
    u64 timeout = timeout_calculate(wait_us);
    struct ext_port *p = &ext[port];

    UNUSED(ctx);
    for (;;) {
        bool last = timeout_expired(timeout);
        u32 on = (hv_s2r_t8142_dispext_pipes(&ext_io) >> (8 * port)) & 0xff;

        if (!on || last)
            return on;
        /* 11: a firmware that went away meanwhile is told by the next step */
        if (p->live)
            ext_serve(p, NULL, timeout_calculate(EXTOFF_QUIET_US));
        else
            udelay(10);
    }
}

/* The stream the firmware's own pages are mapped for: the DART's mapper node has it. */
static int ext_stream(const char *dart_path)
{
    int node = adt_path_offset(adt, dart_path);
    u32 sid;

    if (node < 0)
        return -1;
    ADT_FOREACH_CHILD(adt, node)
    {
        if (adt_is_compatible(adt, node, "iommu-mapper") &&
            ADT_GETPROP(adt, node, "reg", &sid) >= 0 && sid < 256)
            return sid;
    }
    return -1;
}

static bool ext_open(struct ext_port *p, unsigned int port)
{
    char path[32];
    u64 base;

    snprintf(path, sizeof(path), "/arm-io/dart-dcpext%u", port);
    int sid = ext_stream(path);
    if (sid < 0 || !(p->dart = dart_init_adt_display(path, 0, sid))) {
        printf("HV: extoff: %s stream %d cannot be used\n", path, sid);
        return false;
    }

    /*
     * The firmware is given whole addresses.  On a locked stream dart_vm_base() leaves out the
     * bits above the tables' reach, which the maps ignore: take them from the ADT.
     */
    if (ADT_GETPROP(adt, adt_path_offset(adt, path), "vm-base", &base) < 0) {
        printf("HV: extoff: %s does not say where its pages start\n", path);
        return false;
    }
    p->iovad = iovad_init(base + EXTOFF_IOVA_START, base + EXTOFF_IOVA_END);
    if (!p->iovad)
        return false;
    /* 8 */
    unsigned int taken = 0;
    for (u64 iova = base + EXTOFF_IOVA_START; iova < base + EXTOFF_IOVA_END; iova += SZ_16K) {
        if (!dart_translate_silent(p->dart, iova))
            continue;
        if (!iova_reserve(p->iovad, iova, SZ_16K))
            return false;
        taken++;
    }

    snprintf(path, sizeof(path), "/arm-io/dcpext%u", port);
    p->asc = asc_init(path);
    printf("HV: extoff: dcpext%u: stream %d from 0x%lx, %u of its pages in aura's range\n", port,
           sid, base, taken);
    return p->asc;
}

static enum hv_s2r_extoff_answer ext_start(struct ext_port *p, unsigned int port)
{
    static const char *const names[HV_S2R_EXTOFF_PORTS] = {"dcpext0", "dcpext1"};
    struct asc_message old;

    if (!ext_open(p, port))
        return HV_S2R_EXTOFF_NOT_DONE;
    /* 7: never given back */
    p->rtk = rtkit_init(names[port], p->asc, p->dart, p->iovad, NULL, false);
    if (!p->rtk)
        return HV_S2R_EXTOFF_NOT_DONE;

    /* What was sent to the boot loader is no answer to the handshake */
    for (unsigned int i = 0; i < 64 && asc_recv(p->asc, &old); i++)
        printf("HV: extoff: dcpext%u: an old message: 0x%lx for endpoint 0x%x\n", port, old.msg0,
               old.msg1);
    p->live = rtkit_boot_timed(p->rtk, EXTOFF_BOOT_US);
    return p->live ? HV_S2R_EXTOFF_DONE : HV_S2R_EXTOFF_GONE;
}

/* 14: the register of the agent dispext<port>'s bandwidth interrupt belongs to; 0: not found */
static u64 ext_bandwidth(unsigned int port)
{
    struct {
        u8 kind, unknown, number, unknown2;
        u32 interrupt;
        char name[16];
    } PACKED agent;
    char path[32];
    int disp[8], pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    u32 function[3], phandle, len = 0;
    u64 base, size;

    snprintf(path, sizeof(path), "/arm-io/dispext%u", port);
    if (pmgr < 0 || adt_path_offset_trace(adt, path, disp) < 0 ||
        adt_get_reg(adt, disp, "reg", BANDWIDTH_REG, &base, &size) < 0 ||
        ADT_GETPROP(adt, pmgr, "AAPL,phandle", &phandle) < 0 ||
        ADT_GETPROP_ARRAY(adt, adt_path_offset(adt, path), "function-bw_req_interrupt0", function) <
            0 ||
        function[0] != phandle)
        return 0;
    const u8 *agents = adt_getprop(adt, pmgr, "bwr-agent", &len);
    for (u32 at = 0; agents && at + sizeof(agent) <= len; at += sizeof(agent)) {
        memcpy(&agent, agents + at, sizeof(agent));
        u64 offset = BANDWIDTH_BASE + (u64)agent.number * BANDWIDTH_STRIDE;
        if (agent.kind == 1 && agent.interrupt == function[2])
            return offset + sizeof(u64) <= size ? base + offset : 0;
    }
    return 0;
}

static enum hv_s2r_extoff_answer ext_service(struct ext_port *p, unsigned int port)
{
    enum hv_s2r_extoff_answer ret;
    u32 result = 0;

    /* As kboot.c names it to Linux, which numbers the calls anew for each version */
    if (os_firmware.version != V27_2) {
        printf("HV: extoff: no calls known for firmware %s\n", os_firmware.string);
        return HV_S2R_EXTOFF_NOT_DONE;
    }
    p->bandwidth = ext_bandwidth(port);
    if (!p->bandwidth) {
        printf("HV: extoff: dcpext%u: no bandwidth register\n", port);
        return HV_S2R_EXTOFF_NOT_DONE;
    }
    if (!rtkit_has_endpoint(p->rtk, IOMFB_ENDPOINT) ||
        !rtkit_alloc_buffer(p->rtk, &p->shmem, IOMFB_SHMEM_SIZE))
        return HV_S2R_EXTOFF_NOT_DONE;
    dc_cvac_range(p->shmem.bfr, p->shmem.sz); /* 12: its zeroes */
    sysop("dsb sy");

    struct rtkit_message msg = {
        .ep = IOMFB_ENDPOINT,
        .msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_SET_SHMEM) |
               FIELD_PREP(IOMFB_SHMEM_FLAG, IOMFB_SHMEM_FLAG_VALUE) |
               FIELD_PREP(IOMFB_SHMEM_DVA, p->shmem.dva),
    };
    /* The display service wants the allocator's endpoint started before its own */
    if (rtkit_has_endpoint(p->rtk, REMOTE_ALLOC_ENDPOINT) &&
        !rtkit_start_ep(p->rtk, REMOTE_ALLOC_ENDPOINT))
        return HV_S2R_EXTOFF_NOT_DONE;
    if (!rtkit_start_ep(p->rtk, IOMFB_ENDPOINT) || !rtkit_send(p->rtk, &msg))
        return HV_S2R_EXTOFF_NOT_DONE;
    p->timeout = timeout_calculate(EXTOFF_WAIT_US);
    ret = ext_serve(p, &p->initialized, p->timeout);
    if (ret != HV_S2R_EXTOFF_DONE) {
        printf("HV: extoff: the display service did not take its memory\n");
        return ret;
    }
    ret = ext_call(p, IOMFB_CONTEXT_CMD, "A451", NULL, 0, sizeof(result), &result);
    /* Its answer is one byte */
    printf("HV: extoff: dcpext%u: the service's start: %u, %u calls answered\n", port,
           result & 0xff, p->served);
    return ret;
}

static enum hv_s2r_extoff_answer ext_release(struct ext_port *p)
{
    const u32 arg = IOMFB_LINK_OFF_ARG;

    if (!p->initialized || p->depth) /* 3 */
        return HV_S2R_EXTOFF_NOT_DONE;
    p->timeout = timeout_calculate(EXTOFF_WAIT_US);
    return ext_call(p, IOMFB_CONTEXT_CMD, "A550", &arg, sizeof(arg), 0, NULL);
}

static enum hv_s2r_extoff_answer ext_idle(struct ext_port *p)
{
    enum hv_s2r_extoff_answer ret = ext_serve(p, NULL, timeout_calculate(EXTOFF_SERVE_US)); /* 11 */

    p->live = false;
    if (ret == HV_S2R_EXTOFF_GONE)
        return ret;
    if (ret != HV_S2R_EXTOFF_DONE)
        printf("HV: extoff: the firmware is not quiet\n");
    /* 4: stops the CPU only once it acknowledged the idle */
    return rtkit_idle_served(p->rtk) ? HV_S2R_EXTOFF_DONE : HV_S2R_EXTOFF_GONE;
}

static enum hv_s2r_extoff_answer ext_cycle(unsigned int port)
{
    struct hv_s2r_t8142_dispext d;

    printf("HV: extoff: dcpext%u: its power words are lowered next\n", port);
    iodev_console_flush(); /* 5 */
    int ret = hv_s2r_t8142_dispext_cycle(&d, &ext_io, port);
    printf("HV: extoff: dcpext%u: with its power words down: pipes 0x%02x; CPU stuck 0x%x, ADMA "
           "stuck 0x%x, %u words late\n",
           port, d.pipes >> (8 * port), d.stuck, d.adma_stuck, d.late);
    return ret ? HV_S2R_EXTOFF_NOT_DONE : HV_S2R_EXTOFF_DONE;
}

static enum hv_s2r_extoff_answer ext_step(void *ctx, unsigned int port,
                                          enum hv_s2r_extoff_step step)
{
    struct ext_port *p = &ext[port];

    UNUSED(ctx);
    switch (step) {
        case HV_S2R_EXTOFF_START:
            return ext_start(p, port);
        case HV_S2R_EXTOFF_SERVICE:
            return ext_service(p, port);
        case HV_S2R_EXTOFF_RELEASE:
            return ext_release(p);
        case HV_S2R_EXTOFF_IDLE:
            return ext_idle(p);
        case HV_S2R_EXTOFF_CYCLE:
            return ext_cycle(port);
        default:
            return HV_S2R_EXTOFF_NOT_DONE;
    }
}

static const char *ext_step_name(enum hv_s2r_extoff_step step)
{
    static const char *const names[] = {"start", "service",     "release",
                                        "idle",  "power cycle", "no step"};

    return names[min(step, ARRAY_SIZE(names) - 1)];
}

static void ext_note(void *ctx, unsigned int port, enum hv_s2r_extoff_step step,
                     enum hv_s2r_extoff_answer answer, u32 pipes)
{
    static const char *const answers[] = {"done", "not done", "the firmware is gone"};

    UNUSED(ctx);
    printf("HV: extoff: dcpext%u: %s: %s; pipes 0x%02x, CPU power 0x%08x\n", port,
           ext_step_name(step), answers[answer], pipes,
           read32(hv_s2r_t8142_dispext_cpu_word(port)));
}

/* The table's window of the port's ASC is this machine's */
static bool ext_window_ok(unsigned int port)
{
    const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_dispext_windows[port];
    int path[8];
    u64 base, size;

    if (adt_path_offset_trace(adt, w->node, path) < 0 ||
        adt_get_reg(adt, path, "reg", w->idx, &base, &size) < 0)
        return false;
    return base == w->reg_base && size >= w->offset + w->size;
}

void hv_s2r_extoff_boot(void)
{
    static const char *const ends[] = {"left as it was",
                                       "not running",
                                       "its pipes were off",
                                       "off",
                                       "stopped, its pipes still on",
                                       "lost"};
    const struct hv_s2r_extoff_ops ops = {
        .running = ext_running, .pipes = ext_pipes, .step = ext_step, .note = ext_note};
    struct hv_s2r_extoff_result r;
    bool any = false;

    if (chip_id != T8142)
        return;
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++) {
        if (extoff_stop[port] && !ext_window_ok(port)) {
            printf("HV: extoff: dcpext%u is not where it is expected\n", port);
            extoff_stop[port] = false;
        }
        any |= extoff_stop[port];
    }
    if (!any)
        return;

    /* 5: a hang from here on is told by the console ending with the next line */
    printf("HV: extoff: the external display coprocessors, as %u%u, firmware %s\n", extoff_stop[0],
           extoff_stop[1], os_firmware.string);
    iodev_console_flush();

    u64 start = get_ticks();
    hv_s2r_extoff_run(&r, &ops, extoff_stop);
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++)
        printf("HV: extoff: dcpext%u: %s, after %s\n", port, ends[r.end[port]],
               ext_step_name(r.off_after[port]));
    printf("HV: extoff: domains on now 0x%04x, %lu us\n", hv_s2r_t8142_dispext_pipes(&ext_io),
           ticks_to_usecs(get_ticks() - start));
}
