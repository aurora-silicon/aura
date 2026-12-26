/* SPDX-License-Identifier: MIT */
/*
 * The T8152 SSD coprocessor (ANS) as src/nvme.c and src/rtkit.c see it: the mailbox with an RTKit
 * firmware behind it, the NVMe registers with the queue registers 0x4000 higher, linear submission
 * queues with their TCBs, a volatile write cache and the 16 SART entries. It outlives the boot
 * stages that use it. Time moves with each register read and poll.
 */
#include <stdarg.h>
#include <stdio.h>
#include <sys/mman.h>

#include "ans.h"
#undef free
#undef printf

struct ans_behaviour ans;
u32 ans_adt = BIT(0);

void *adt;
u32 chip_id = T8152;
struct vector_args next_stage;
typeof(cur_boot_args) cur_boot_args;

static u64 now;
static unsigned broken;

#define RULE(ok, ...)                                                                              \
    do {                                                                                           \
        if (!(ok)) {                                                                               \
            printf("BROKEN RULE: " __VA_ARGS__);                                                   \
            printf("\n");                                                                          \
            broken++;                                                                              \
        }                                                                                          \
    } while (0)

/* RAM below 2^42: buffer messages carry no more address bits (tests/rtkit_boot_host/main.c) */
#define RAM_SIZE 0x400000UL
static u8 *ram;
static size_t ram_used;

static void ram_map(void)
{
    static const uintptr_t hints[] = {0x10000000UL, 0x200000000UL};

    for (unsigned i = 0; i < ARRAY_SIZE(hints) && !ram; i++) {
        u8 *p = mmap((void *)hints[i], RAM_SIZE, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (p != MAP_FAILED && (uintptr_t)p < (1UL << 42) && !((uintptr_t)p & (SZ_16K - 1)))
            ram = p;
    }
    if (!ram) {
        printf("no RAM below 2^42\n");
        exit(4);
    }
}
void *host_memalign(size_t align, size_t size)
{
    ram_used = ALIGN_UP(ram_used, align);
    assert(size <= RAM_SIZE - ram_used);
    ram_used += size;
    return ram + ram_used - size;
}
void host_free(void *p)
{
    if ((u8 *)p < ram || (u8 *)p >= ram + RAM_SIZE)
        free(p);
}

/* SART: iBoot uses four entries, and nobody gives one back. */
static struct {
    u64 addr, size;
} sart[16];

unsigned ans_sart_used(void)
{
    unsigned n = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(sart); i++)
        n += sart[i].size != 0;
    return n;
}
bool sart_add_allowed_region(sart_dev_t *s, void *p, size_t size)
{
    (void)s;
    for (unsigned i = 0; i < ARRAY_SIZE(sart); i++) {
        if (sart[i].size)
            continue;
        sart[i].addr = (uintptr_t)p;
        sart[i].size = size;
        return true;
    }
    return false;
}
bool sart_covers(sart_dev_t *s, u64 p, size_t size)
{
    (void)s;
    for (unsigned i = 0; i < ARRAY_SIZE(sart); i++)
        if (p >= sart[i].addr && size <= sart[i].size && p - sart[i].addr <= sart[i].size - size)
            return true;
    return false;
}
int sart_get_entries(sart_dev_t *s, struct sart_entry *entries, int max)
{
    (void)s;
    int n = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(sart) && n < max; i++)
        if (sart[i].size)
            entries[n++] = (struct sart_entry){i, 0xff, sart[i].addr, sart[i].size};
    return n;
}

/* The RTKit management protocol, as the firmware sees it */
#define TYPE(v)      ((u64)(v) << 52)
#define MSG_TYPE(m)  (((m) >> 52) & 0xff)
#define HELLO        1
#define HELLO_ACK    2
#define START_EP     5
#define IOP_PWR      6
#define IOP_PWR_ACK  7
#define EPMAP        8
#define AP_PWR       0xb
#define EPMAP_DONE   BIT(51)
#define PWR_QUIESCED 0x10
#define PWR_ON       0x20
#define PWR_INIT     0x220
#define EP_CRASHLOG  1
#define EP_SYSLOG    2
#define EP_IOREPORT  4
#define BUFFER_REQ   1
#define SYSLOG_LOG   5
#define SYSLOG_INIT  8

/* Records in the firmware's log: with all of them unanswered it stops taking commands. */
#define LOG_RECORDS 8
#define LOG_STRIDE  0x100

static struct asc_message to_ap[64];
static unsigned to_ap_head, to_ap_tail;
/*
 * session: from the HELLO to the acknowledged quiesce. The firmware says HELLO once in it. work:
 * until when it is busy with what this start gave it to do. shut_down: the last session ended in
 * (or iBoot left it after) a normal shutdown.
 */
static struct {
    bool session, on, ap_on, dead, shut_down;
    u64 work, quiesce_at;
    u64 buffer[8];
    unsigned log_next, unanswered;
} fw;

static struct {
    u32 reg[0x40000 / 4];
    bool was_ready;
    u64 ready_at, stopped_at, shutdown_at;
    unsigned starts;
    u64 cq[2], sq[2]; /* 0: admin, 1: I/O */
    unsigned tail[2], phase[2];
    struct {
        u64 done_at;
        unsigned q, tag, status;
    } cmd;
} ctrl;

/* One word stands for a block's content. */
#define BLOCKS 256
static u32 flash[BLOCKS], cache[BLOCKS];

static void post(u32 ep, u64 msg)
{
    assert(to_ap_tail - to_ap_head < 64);
    to_ap[to_ap_tail++ % 64] = (struct asc_message){.msg0 = msg, .msg1 = ep};
}

static void log_record(void)
{
    u64 rec = fw.buffer[EP_SYSLOG] + (u64)(fw.log_next % LOG_RECORDS) * LOG_STRIDE;

    RULE(sart_covers(NULL, rec, LOG_STRIDE), "the firmware logs to memory nobody granted");
    memset((void *)rec, 0, LOG_STRIDE);
    strcpy((char *)rec + 8, "model"); /* struct syslog_log */
    strcpy((char *)rec + 32, "record");
    post(EP_SYSLOG, TYPE(SYSLOG_LOG) | fw.log_next++ % LOG_RECORDS);
    fw.unanswered++;
}
void ans_log(unsigned count)
{
    while (count--)
        log_record();
}
unsigned ans_unanswered(void)
{
    return fw.unanswered;
}
bool ans_shut_down(void)
{
    return fw.shut_down;
}

void ans_crash(void)
{
    static const u32 hdr[8] = {'CLHE', 0, SZ_16K, 0}, entry[4] = {'Cstr', 0, 0, 16 + 4 + 16};
    u8 *log = (u8 *)fw.buffer[EP_CRASHLOG];

    RULE(sart_covers(NULL, (uintptr_t)log, SZ_16K), "the crash log is in memory nobody granted");
    memcpy(log, hdr, sizeof(hdr));
    memcpy(log + 32, entry, sizeof(entry));
    memcpy(log + 52, "model ANS panic", 16);
    memcpy(log + 68, hdr, 4);
    fw.dead = true;
    post(EP_CRASHLOG, TYPE(BUFFER_REQ) | (SZ_16K >> 12) << 44 | fw.buffer[EP_CRASHLOG]);
}

#define EN         BIT(0)
#define SHN        (3UL << 14)
#define Q(r)       (0x4000 + (r)) /* nvme-secure-reg-layout */
#define CC         0x14
#define CSTS       0x1c
#define AQA        Q(0x24)
#define ASQ        Q(0x28)
#define ACQ        Q(0x30)
#define IOSQ       Q(0x1200)
#define IOCQ       Q(0x1208)
#define IOQA       Q(0x1210)
#define LINEAR_SQ  0x2813c
#define TCBS_NUM   0x28100
#define TCBS_ADMIN 0x28108
#define TCBS_IO    0x28110

static u64 reg64(u32 off)
{
    return ctrl.reg[off / 4] | (u64)ctrl.reg[off / 4 + 1] << 32;
}
static bool enabled(void)
{
    return ctrl.reg[CC / 4] & EN;
}
static bool ready(void)
{
    return enabled() ? ctrl.ready_at && now >= ctrl.ready_at
                     : ctrl.was_ready && now < ctrl.stopped_at;
}

static void commit_cache(void)
{
    memcpy(flash, cache, sizeof(flash));
}
u32 ans_on_flash(u64 lba)
{
    return flash[lba];
}

struct sqe {
    u8 opcode, flags, tag, rsvd;
    u32 nsid, cdw2, cdw3;
    u64 metadata, prp1, prp2;
    u32 cdw10, cdw11, cdw12, rest[3];
};
struct tcb {
    u8 opcode, dma_flags, slot, unk;
    u32 len;
    u64 unk1[2], prp1, prp2;
};

/* A doorbell: what the command does happens at once, its completion later. */
static void submit(unsigned q, u32 tag)
{
    const struct sqe *c = (const struct sqe *)(q ? ctrl.sq[1] : reg64(ASQ)) + tag;
    const struct tcb *t = (const struct tcb *)(reg64(q ? TCBS_IO : TCBS_ADMIN) + tag * 128UL);
    u64 us = 20;
    unsigned status = 0;

    RULE(ready(), "command to a controller that is not ready");
    RULE(!ctrl.cmd.done_at, "second command before the first completed");
    if (!ready() || fw.dead)
        return;
    if (q && (!ctrl.sq[1] || reg64(IOSQ) != ctrl.sq[1] || reg64(IOCQ) != ctrl.cq[1])) {
        RULE(false, "I/O command without the I/O queue registers");
        ans_crash();
        return;
    }
    RULE(t->prp1 == c->prp1 && t->slot == tag, "command and TCB differ");
    if (!q) {
        bool sq = c->opcode == 0x00 || c->opcode == 0x01, create = c->opcode & 1;
        u64 *base = sq ? &ctrl.sq[1] : &ctrl.cq[1];
        RULE(c->opcode <= 5 && c->cdw10 << 16 == 1 << 16, "unknown admin command");
        /* An SQ needs its CQ, which cannot go before it. */
        if (create ? *base || (sq && !ctrl.cq[1]) || (ctrl.starts > 1 && c->opcode == ans.refuses)
                   : !*base || (!sq && ctrl.sq[1]))
            status = 1;
        else
            *base = create ? c->prp1 : 0;
        ctrl.tail[1] = 0;
        ctrl.phase[1] = 1;
    } else if (c->opcode == 0) {
        if (ans.flush_fails)
            status = 6;
        else
            commit_cache();
        us = 51000;
    } else {
        u64 lba = c->cdw10 | (u64)c->cdw11 << 32;
        for (u32 i = 0; i <= c->cdw12; i++) {
            u64 page = !i ? c->prp1 : c->cdw12 == 1 ? c->prp2 : ((const u64 *)c->prp2)[i - 1];
            assert(lba + i < BLOCKS);
            if (c->opcode == 1)
                cache[lba + i] = *(u32 *)page;
            for (unsigned w = 0; c->opcode == 2 && w < SZ_4K / 4; w++)
                ((u32 *)page)[w] = cache[lba + i] ^ w;
        }
        us = 80;
    }
    ctrl.cmd.done_at = now + us;
    ctrl.cmd.q = q;
    ctrl.cmd.tag = tag;
    ctrl.cmd.status = status;
}

static void complete(void)
{
    unsigned q = ctrl.cmd.q;
    struct {
        u64 result;
        u32 rsvd;
        u16 tag, status;
    } *cqe = (void *)((q ? ctrl.cq[1] : reg64(ACQ)) + ctrl.tail[q] * 16UL);

    ctrl.cmd.done_at = 0;
    if (q && !ctrl.cq[1])
        return;
    cqe->tag = ctrl.cmd.tag;
    cqe->status = ctrl.cmd.status << 1 | ctrl.phase[q];
    if (++ctrl.tail[q] == 64) {
        ctrl.tail[q] = 0;
        ctrl.phase[q] ^= 1;
    }
}

/* Everything that happens by itself */
static void tick(u64 usec)
{
    now += usec;
    if (now > 1000000000UL) {
        printf("wait never ended\n");
        exit(3);
    }
    if (fw.dead)
        return;
    if (ctrl.shutdown_at && now >= ctrl.shutdown_at) {
        commit_cache();
        fw.shut_down = true;
    }
    if (ctrl.starts && enabled() && ready() && !ctrl.was_ready) {
        ctrl.was_ready = true;
        ans_log(7); /* "boot: mode normal" and its power budget */
    }
    if (ctrl.cmd.done_at && now >= ctrl.cmd.done_at && fw.unanswered < LOG_RECORDS)
        complete();
    if (fw.quiesce_at && now >= fw.quiesce_at && !ans.no_quiesce) {
        fw.quiesce_at = 0;
        if (ans.crash_in_quiesce) {
            ans_crash();
            return;
        }
        fw.session = fw.on = false;
        fw.unanswered = 0;
        post(0, TYPE(IOP_PWR_ACK) | PWR_QUIESCED);
    }
}

void ans_wait(u64 usec)
{
    while (usec--)
        tick(1);
}

static void write_cc(u32 val)
{
    bool was = enabled();

    ctrl.reg[CC / 4] = val;
    if (!was && (val & EN)) {
        RULE(fw.on, "controller enabled without a session");
        RULE(reg64(ASQ) && reg64(ACQ) && ctrl.reg[AQA / 4] && reg64(TCBS_ADMIN) && reg64(TCBS_IO) &&
                 ctrl.reg[TCBS_NUM / 4] && ctrl.reg[IOQA / 4] && (ctrl.reg[LINEAR_SQ / 4] & 1),
             "controller enabled before its queue registers were set");
        ctrl.starts++;
        ctrl.was_ready = false;
        ctrl.tail[0] = 0;
        ctrl.phase[0] = 1;
        ctrl.ready_at = ans.never_ready && ctrl.starts > 1 ? 0 : now + ans.start + ans.recovery;
        ans.recovery = 0;
    } else if (was && !(val & EN)) {
        ctrl.was_ready = ctrl.ready_at && now >= ctrl.ready_at;
        ctrl.stopped_at = now + ans.disable;
        ctrl.ready_at = ctrl.shutdown_at = 0;
        ctrl.sq[1] = ctrl.cq[1] = ctrl.cmd.done_at = 0;
    } else if ((val & SHN) == 1UL << 14 && !ctrl.shutdown_at) {
        ctrl.shutdown_at = max(now, fw.work) + 1000;
    }
}

#define NVME          0x325cc0000UL
#define THIS_LAYOUT() RULE(ans_adt == BIT(0), "a register of T8152's on another Mac")

u32 read32(u64 addr)
{
    u32 off = addr - NVME;

    THIS_LAYOUT();
    tick(1);
    assert(addr >= NVME && addr - NVME < sizeof(ctrl.reg));
    if (off == CSTS)
        return (ready() ? 1 : 0) | (fw.dead ? 2 : 0) |
               (!ctrl.shutdown_at         ? 0
                : now >= ctrl.shutdown_at ? 2 << 2
                                          : 1 << 2);
    if (off == 0x1300)
        return fw.on ? 0xde71ce55 : 0;
    return ctrl.reg[off / 4];
}

void write32(u64 addr, u32 val)
{
    u32 off = addr - NVME;
    bool queue = (off & ~4U) == ASQ || (off & ~4U) == ACQ || off == AQA || off == IOQA ||
                 off == TCBS_NUM || (off >= TCBS_ADMIN && off < TCBS_IO + 8);

    THIS_LAYOUT();
    assert(addr >= NVME && addr - NVME < sizeof(ctrl.reg));
    if (off == CC) {
        write_cc(val);
        return;
    }
    RULE(!queue || (!enabled() && !ready()), "queue register 0x%x written to a running controller",
         off);
    RULE(!((off & ~0xcU) == IOSQ && ctrl.sq[1] && !val && ctrl.reg[off / 4]),
         "I/O queue register cleared under its queue");
    ctrl.reg[off / 4] = val;
    if (off == 0x2490c || off == 0x24910)
        submit(off == 0x24910, val);
}

int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{
    for (u64 end = now + timeout; now < end;)
        if ((read32(addr) & mask) == target)
            return 0;
    return -1;
}

/* What aura sends */
bool asc_send(asc_dev_t *asc, const struct asc_message *m)
{
    u32 type = MSG_TYPE(m->msg0), state = m->msg0 & 0xffff, ep = m->msg1;

    (void)asc;
    if (fw.dead)
        return true;
    if (ep == EP_SYSLOG && type == SYSLOG_LOG) {
        RULE(fw.unanswered, "a log record acknowledged twice");
        fw.unanswered--;
    } else if (ep) {
        RULE(type == BUFFER_REQ && !fw.buffer[ep] && (m->msg0 & GENMASK(41, 0)),
             "unexpected message to endpoint %u", ep);
        fw.buffer[ep] = m->msg0 & GENMASK(41, 0);
        if (fw.buffer[EP_CRASHLOG] && fw.buffer[EP_SYSLOG] && fw.buffer[EP_IOREPORT]) {
            fw.on = true;
            post(0, TYPE(IOP_PWR_ACK) | PWR_ON);
            post(EP_SYSLOG, TYPE(SYSLOG_INIT) | (u64)(LOG_STRIDE - 32) << 24 | LOG_RECORDS);
        }
    } else if (type == IOP_PWR && state == PWR_INIT && !fw.session) {
        bool work = fw.shut_down;
        memset(&fw, 0, sizeof(fw));
        fw.session = true;
        fw.work = now + (work ? ans.work : 8000);
        ctrl.starts = 0;
        post(0, TYPE(HELLO) | 12UL << 16 | 11);
    } else if (type == HELLO_ACK) {
        post(0, TYPE(EPMAP) | EPMAP_DONE | BIT(0) | BIT(EP_CRASHLOG) | BIT(EP_SYSLOG) |
                    BIT(EP_IOREPORT));
    } else if (type == START_EP) {
        u32 to = (m->msg0 >> 32) & 0xff;
        post(to, TYPE(BUFFER_REQ) | (to == EP_IOREPORT ? 8UL : 4UL) << 44);
    } else if (type == AP_PWR) {
        fw.ap_on = state == PWR_ON;
        post(0, TYPE(AP_PWR) | state);
    } else if (type == IOP_PWR && state == PWR_QUIESCED) {
        RULE(!enabled() && !ready(), "quiesced under a running controller");
        RULE(fw.session && !fw.ap_on, "quiesced before the AP's side");
        fw.quiesce_at = max(now, fw.work) + 1000;
    }
    return true;
}

bool asc_can_recv(asc_dev_t *asc)
{
    (void)asc;
    return to_ap_head != to_ap_tail;
}
bool asc_recv(asc_dev_t *asc, struct asc_message *msg)
{
    tick(1);
    if (!asc_can_recv(asc))
        return false;
    *msg = to_ap[to_ap_head++ % 64];
    return true;
}
bool asc_recv_timeout(asc_dev_t *asc, struct asc_message *msg, u32 delay_usec)
{
    for (u64 end = now + delay_usec; now < end;)
        if (asc_recv(asc, msg))
            return true;
    return false;
}

void ans_leave_running(void)
{
    ctrl.sq[1] = ctrl.cq[1] = 0;
}
bool ans_answers_hello(void)
{
    return !fw.dead && !fw.session && !enabled() && !ready() && !asc_can_recv(NULL);
}
unsigned ans_broken_rules(void)
{
    return broken;
}
void ans_recover(void)
{
    /* A J873g's log of such a boot: ready after 1183 ms, quiesced 2.87 s after the handshake */
    ans.recovery = 1180000;
    ans.work = 2870000;
}

void ans_reset(void)
{
    ram_map();
    cur_boot_args.phys_base = (uintptr_t)ram;
    cur_boot_args.mem_size = RAM_SIZE;
    for (unsigned i = 0; i < 4; i++)
        sart[i].addr = sart[i].size = SZ_16K;
    for (unsigned i = 0; i < BLOCKS; i++)
        flash[i] = cache[i] = 0x5a5a0000 + i;
    fw.shut_down = true;      /* iBoot's */
    ctrl.reg[0] = 240U << 24; /* CAP.TO */
    ans = (struct ans_behaviour){.start = 3000, .work = 680000, .disable = 100};
}

/* utils.h */
u64 get_ticks(void)
{
    return now;
}
u64 timeout_calculate(u32 usec)
{
    return now + usec;
}
bool timeout_expired(u64 timeout)
{
    tick(1);
    return now >= timeout;
}
void udelay(u32 usec)
{
    ans_wait(usec);
}
int debug_printf(const char *fmt, ...)
{
    static bool midline;
    va_list ap;

    if (!midline)
        printf("%8.3f | ", now / 1e6);
    midline = fmt[strlen(fmt) - 1] != '\n';
    va_start(ap, fmt);
    int n = vprintf(fmt, ap);
    va_end(ap);
    return n;
}

/* adt.h: /arm-io/ans of T8152 */
int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    return strcmp(path, "/arm-io/ans") ? -1 : 1;
}
int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    (void)offsets;
    return adt_path_offset(a, path);
}
int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a;
    (void)path;
    assert(!strcmp(prop, "reg") && idx == 3);
    *addr = NVME;
    if (size)
        *size = sizeof(ctrl.reg);
    return 0;
}
const void *adt_get_property(const void *a, int node, const char *name)
{
    (void)a;
    return node == 1 && ((ans_adt & BIT(0) && !strcmp(name, "nvme-secure-reg-layout")) ||
                         (ans_adt & BIT(1) && !strcmp(name, "nvme-secure-bar")))
               ? ""
               : NULL;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    *len = 0;
    return adt_get_property(a, node, name);
}

/* The coprocessor's CPU runs from iBoot on, and nobody stops or resets it on T8152. */
static struct asc_dev {
    int unused;
} asc_dev;
asc_dev_t *asc_init(const char *path)
{
    (void)path;
    return &asc_dev;
}
bool asc_cpu_running(asc_dev_t *asc)
{
    (void)asc;
    return true;
}
bool asc_is_v8(asc_dev_t *asc)
{
    (void)asc;
    return true;
}
int asc_get_iop_node(asc_dev_t *asc)
{
    (void)asc;
    return -1;
}
void asc_cpu_start(asc_dev_t *asc)
{
    (void)asc;
}
void asc_free(asc_dev_t *asc)
{
    (void)asc;
}
sart_dev_t *sart_init(const char *path)
{
    (void)path;
    return (sart_dev_t *)&asc_dev;
}
void sart_free(sart_dev_t *s)
{
    (void)s;
}
void sart_release(sart_dev_t *s)
{
    (void)s;
}
void dc_civac_range(void *addr, size_t length)
{
    (void)addr;
    (void)length;
}
void dc_cvac_range(void *addr, size_t length)
{
    (void)addr;
    (void)length;
}
uint64_t ram_base;
u64 mem_size_actual;

/* Paths of other SoCs and other coprocessors */
#define NEVER(decl)                                                                                \
    decl                                                                                           \
    {                                                                                              \
        printf("%s() on T8152's SSD\n", __func__);                                                 \
        abort();                                                                                   \
    }
NEVER(void asc_cpu_stop(asc_dev_t *asc))
NEVER(u32 asc_cpu_status(asc_dev_t *asc))
NEVER(bool asc_cpu_idle(asc_dev_t *asc))
NEVER(void asc_i2a_enable(asc_dev_t *asc, bool on))
NEVER(int pmgr_reset(int die, const char *name))
NEVER(int pmgr_reset_held(int die, const char *name))
NEVER(int pmgr_power_is_on(int die, const char *name))
NEVER(int pcie_init(void))
NEVER(int pcie_ans_power_on(void))
NEVER(int pcie_ans_power_off(void))
NEVER(bool adt_is_compatible(const void *a, int node, const char *compat))
NEVER(bool sart_remove_allowed_region(sart_dev_t *s, void *p, size_t size))
NEVER(bool sart_set_entries(sart_dev_t *s, const struct sart_entry *entries, int count))
NEVER(bool sart_get_allowed(sart_dev_t *s, int index, u64 *paddr, size_t *sz))
NEVER(bool sart_set_allowed(sart_dev_t *s, int index, u64 paddr, size_t sz))
NEVER(bool sart_clear_entry(sart_dev_t *s, int index))
NEVER(bool dart_has_failed(dart_dev_t *dart))
NEVER(int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len))
NEVER(bool dart_unmap_checked(dart_dev_t *dart, uintptr_t iova, size_t len))
NEVER(void *dart_translate_range(dart_dev_t *dart, uintptr_t iova, size_t len))
NEVER(void *dart_translate_silent(dart_dev_t *dart, uintptr_t iova))
NEVER(u64 dart_iova_mask(dart_dev_t *dart))
NEVER(u64 iova_alloc(iova_domain_t *iovad, size_t sz))
NEVER(void iova_free(iova_domain_t *iovad, u64 addr, size_t sz))
