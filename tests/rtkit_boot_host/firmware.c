/* SPDX-License-Identifier: MIT */
/*
 * A scripted RTKit firmware behind a host ASC mailbox, for src/rtkit.c and src/smc.c compiled on
 * the host (tests/python/test_rtkit_boot_firmware.py). Time only moves when aura polls the mailbox,
 * so a wait that never ends is caught by a step budget instead of hanging the test.
 */
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>

#include "fw.h"
#include "stubs.h"

void *adt;
u32 chip_id = 0x6050;

/* Message fields as the firmware sees them (the RTKit management protocol). */
#define TYPE(v)       (((u64)(v)) << 52)
#define MSG_TYPE(m)   (((m) >> 52) & 0xff)
#define HELLO         1
#define HELLO_ACK     2
#define START_EP      5
#define IOP_PWR       6
#define IOP_PWR_ACK   7
#define EPMAP         8
#define AP_PWR        0xb
#define EPMAP_DONE    BIT(51)
#define PWR_ON        0x20
#define PWR_QUIESCED  0x10
#define PWR_IDLE      0x201
#define EP_OSLOG      8
#define EP_CRASHLOG   1
#define BUFFER_REQ    1
#define OSLOG_TYPE(m) ((m) >> 56)
#define EP_SMC        0x20
#define SMC_WRITE     0x11
#define SMC_INIT      0x17
#define SMC_NOTIFY    0x18

struct fw fw;

static u64 now_us;
static unsigned long steps;

static struct asc_message queue[64];
static unsigned q_head, q_tail;

static void fw_post(u32 ep, u64 msg)
{
    assert(q_tail - q_head < 64);
    queue[q_tail++ % 64] = (struct asc_message){.msg0 = msg, .msg1 = ep};
}

u64 fw_now_us(void)
{
    return now_us;
}

void fw_reset(void)
{
    memset(&fw, 0, sizeof(fw));
    q_head = q_tail = 0;
    now_us = 0;
    steps = 0;
}

/* The SMC's shared memory: its address is the answer to SMC_INITIALIZE. */
static u32 smc_shmem[SZ_16K / 4] __attribute__((aligned(SZ_16K)));

/* The SMC as a guest OS leaves it (FW_SMC_*), before aura looks for a session on it. */
void fw_smc_start(u32 mode)
{
    fw.mode = mode;
    fw.cpu_running = mode & (FW_SMC_LIVE | FW_SMC_ASLEEP | FW_SMC_DEAD);
    fw.smc_up = mode & FW_SMC_LIVE;
    if (mode & FW_SMC_LIVE)
        fw_post(EP_SMC, (0x1234UL << 32) | SMC_NOTIFY);
}

static void fw_smc_receive(u64 msg)
{
    if (!fw.smc_up)
        return;
    if ((msg & 0xff) == SMC_INIT) {
        if (fw.mode & FW_SMC_GUEST_REPLY) {
            fw_post(EP_SMC, 0x0000000000013000UL);
            fw_post(EP_SMC, 0x0000006400013000UL);
        }
        if (fw.mode & FW_SMC_BAD_SHMEM_EDGE) {
            fw_post(EP_SMC, (uintptr_t)smc_shmem + 2);
            fw_post(EP_SMC, (uintptr_t)smc_shmem + sizeof(smc_shmem) - 4);
        }
        fw_post(EP_SMC, (uintptr_t)smc_shmem);
    } else if ((msg & 0xff) == SMC_WRITE) {
        fw.smc_key = msg >> 32;
        fw.smc_value = smc_shmem[0];
        fw.smc_writes++;
        fw_post(EP_SMC, msg & 0xf000);
    }
}

/* Every endpoint the firmware asked to start was started: it may report IOP power now. */
static void fw_maybe_power_on(void)
{
    if (fw.iop_on || (fw.started_eps | BIT(0)) != fw.epmap)
        return;
    if ((fw.mode & FW_OSLOG_REQUEST) && !fw.oslog_answered)
        return;
    fw.iop_on = true;
    fw_post(0, TYPE(IOP_PWR_ACK) | PWR_ON);
}

static void fw_receive(const struct asc_message *m)
{
    assert(fw.n_sent < FW_MAX_LOG);
    fw.sent[fw.n_sent].ep = m->msg1;
    fw.sent[fw.n_sent++].msg = m->msg0;

    if (m->msg1 == EP_SMC) {
        fw_smc_receive(m->msg0);
        return;
    }
    if (m->msg1 == EP_OSLOG) {
        if (OSLOG_TYPE(m->msg0) == 1) {
            fw.oslog_answered = true;
            fw_maybe_power_on();
        } else if (OSLOG_TYPE(m->msg0) == 2) {
            if (m->msg0 == fw.oslog_counter_msg)
                fw.counter_echoed = true;
        }
        return;
    }
    if (m->msg1 != 0 || (fw.mode & FW_SMC_DEAD))
        return;

    switch (MSG_TYPE(m->msg0)) {
        case IOP_PWR:
            if ((m->msg0 & 0xffff) == PWR_IDLE) {
                fw.idle_asks++;
                if (fw.mode & FW_IDLE_LATE)
                    fw.idle_ack_at = now_us + 3000000;
                else if (!(fw.mode & FW_IDLE_NEVER)) {
                    fw.idle_acked = true;
                    fw_post(0, TYPE(IOP_PWR_ACK) | PWR_IDLE);
                }
            } else if ((m->msg0 & 0xffff) == 0x220 && (fw.mode & FW_SMC_LIVE))
                break; /* the session is up already: no second HELLO */
            else if ((m->msg0 & 0xffff) == 0x220)
                fw_post(0, TYPE(HELLO) | (12UL << 16) | 11);
            else
                fw_post(0, TYPE(IOP_PWR_ACK) | (m->msg0 & 0xffff));
            if ((m->msg0 & 0xffff) == PWR_IDLE) {
                assert(fw.ap_state == PWR_IDLE);
                fw.iop_idle = true;
                fw.counter_echoed = !(fw.mode & FW_IDLE_COUNTER);
            }
            break;
        case HELLO_ACK:
            fw_post(0, TYPE(EPMAP) | EPMAP_DONE | fw.epmap);
            break;
        case EPMAP:
            /* A warm firmware's endpoints still run: power on, or crash with its log's address. */
            if (!(fw.mode & FW_WARM) || !(m->msg0 & EPMAP_DONE))
                break;
            if (fw.mode & FW_WARM_CRASH) {
                fw_post(EP_CRASHLOG,
                        TYPE(BUFFER_REQ) | ((fw.crashlog_size >> 12) << 44) | fw.crashlog);
            } else {
                fw.iop_on = true;
                fw_post(0, TYPE(IOP_PWR_ACK) | PWR_ON);
            }
            break;
        case START_EP: {
            unsigned ep = (m->msg0 >> 32) & 0xff;
            if (ep == EP_SMC) {
                fw.smc_up = true;
                break;
            }
            fw.started_eps |= BIT(ep);
            if (ep == EP_OSLOG && (fw.mode & FW_OSLOG_REQUEST))
                fw_post(EP_OSLOG, (1UL << 56) | (4UL << 36));
            fw_maybe_power_on();
            break;
        }
        case AP_PWR: {
            u32 state = m->msg0 & 0xffff;
            if (state == PWR_IDLE && (fw.mode & FW_AP_IDLE_NEVER))
                break;
            if (state == PWR_ON && (fw.mode & FW_OSLOG_COUNTER)) {
                /* One cumulative channel-zero log counter, as a DCP sends after its start. */
                fw.oslog_counter_msg = (2UL << 56) | 0x1234;
                if (fw.mode & FW_OSLOG_OTHER_CHANNEL)
                    fw.oslog_counter_msg |= 1UL << 32;
                fw_post(EP_OSLOG, fw.oslog_counter_msg);
            }
            /* A firmware with a counter outstanding takes no AP quiesce notice. */
            if (state == PWR_QUIESCED && (fw.mode & FW_OSLOG_COUNTER) &&
                !(fw.mode & FW_OSLOG_OTHER_CHANNEL) && !fw.counter_echoed)
                break;
            fw.ap_state = state;
            fw_post(0, TYPE(AP_PWR) | state);
            break;
        }
    }
}

/* aura's side of the mailbox. */
static void tick(void)
{
    now_us += 10;
    if (++steps > 10000000UL) {
        fprintf(stderr, "wait never ended (%lu polls, %lu us)\n", steps, (unsigned long)now_us);
        exit(3);
    }
}

bool asc_recv(asc_dev_t *asc, struct asc_message *msg)
{
    (void)asc;
    tick();
    if (fw.idle_ack_at && now_us >= fw.idle_ack_at) {
        fw.idle_ack_at = 0;
        fw.idle_acked = true;
        fw_post(0, TYPE(IOP_PWR_ACK) | PWR_IDLE);
    }
    if (q_head == q_tail)
        return false;
    *msg = queue[q_head++ % 64];
    /* Its last word follows the acknowledged idle: it goes out only with the mailbox open. */
    if (fw.iop_idle && !fw.counter_echoed && !fw.recv_off && q_head == q_tail &&
        !fw.oslog_counter_msg) {
        fw.oslog_counter_msg = (2UL << 56) | 0x99;
        fw_post(EP_OSLOG, fw.oslog_counter_msg);
    }
    return true;
}

bool asc_recv_timeout(asc_dev_t *asc, struct asc_message *msg, u32 delay_usec)
{
    u64 end = now_us + delay_usec;
    while (now_us < end)
        if (asc_recv(asc, msg))
            return true;
    return false;
}

bool asc_send(asc_dev_t *asc, const struct asc_message *msg)
{
    (void)asc;
    if ((fw.mode & FW_IDLE_SEND_FULL) && msg->msg1 == 0 && MSG_TYPE(msg->msg0) == IOP_PWR &&
        (msg->msg0 & 0xffff) == PWR_IDLE)
        return false;
    fw_receive(msg);
    return true;
}

bool asc_can_recv(asc_dev_t *asc)
{
    (void)asc;
    return q_head != q_tail;
}

bool asc_is_v8(asc_dev_t *asc)
{
    (void)asc;
    return fw.mode & FW_V8_MAILBOX;
}

void asc_cpu_start(asc_dev_t *asc)
{
    (void)asc;
    if ((fw.mode & FW_WARM) && !fw.cpu_running)
        fw_post(0, TYPE(HELLO) | (12UL << 16) | 11);
    fw.cpu_running = true;
}
void asc_cpu_stop(asc_dev_t *asc)
{
    (void)asc;
    fw.cpu_running = false;
}
bool asc_cpu_running(asc_dev_t *asc)
{
    (void)asc;
    return fw.cpu_running;
}
bool asc_cpu_idle(asc_dev_t *asc)
{
    (void)asc;
    return fw.idle_acked && fw.counter_echoed &&
           !(fw.mode & (FW_IDLE_NOT_SHOWN | FW_IDLE_CPU_BUSY));
}
u32 asc_cpu_status(asc_dev_t *asc)
{
    return asc_cpu_idle(asc) ? 0x6e : 0x4c;
}
void asc_i2a_enable(asc_dev_t *asc, bool on)
{
    (void)asc;
    fw.recv_off = !on;
}
asc_dev_t *asc_init(const char *path)
{
    (void)path;
    return (asc_dev_t *)0x1;
}
void asc_free(asc_dev_t *asc)
{
    (void)asc;
}
#define ADT_NODE_SMC_NUB 42

int asc_get_iop_node(asc_dev_t *asc)
{
    (void)asc;
    return (fw.mode & FW_SMC_NO_SRAM_RANGE) ? -1 : ADT_NODE_SMC_NUB;
}

u64 timeout_calculate(u32 usec)
{
    return now_us + usec;
}
bool timeout_expired(u64 timeout)
{
    tick();
    return now_us >= timeout;
}
void udelay(u32 usec)
{
    now_us += usec;
}
void mdelay(u32 msec)
{
    now_us += msec * 1000UL;
}

int debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(fw.log + fw.log_len, sizeof(fw.log) - fw.log_len, fmt, ap);
    va_end(ap);
    if (n > 0)
        fw.log_len = min(fw.log_len + (size_t)n, sizeof(fw.log) - 1);
    return n;
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!(fw.mode & FW_SMC_NO_SRAM_RANGE) && !strcmp(path, "/arm-io/smc/iop-smc-nub"))
        return ADT_NODE_SMC_NUB;
    return -1;
}
int adt_getprop_copy(const void *a, int node, const char *name, void *out, size_t len)
{
    (void)a;
    if (node == ADT_NODE_SMC_NUB && len == sizeof(u64)) {
        u64 val;
        if (!strcmp(name, "region-base"))
            val = (uintptr_t)smc_shmem;
        else if (!strcmp(name, "region-size"))
            val = sizeof(smc_shmem);
        else
            return -1;
        memcpy(out, &val, sizeof(val));
        return (int)len;
    }
    return -1;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    (void)a;
    (void)node;
    (void)name;
    (void)len;
    return NULL;
}
bool adt_is_compatible(const void *a, int node, const char *c)
{
    (void)a;
    (void)node;
    (void)c;
    return false;
}

/* The DCP's buffers: one host page per request, mapped 1:1 at a fixed I/O address. */
static u8 dma_pool[8][SZ_16K] __attribute__((aligned(SZ_16K)));
static unsigned dma_next;

void *memalign(size_t align, size_t size)
{
    (void)align;
    assert(size <= SZ_16K && dma_next < 8);
    return dma_pool[dma_next++];
}
bool dart_has_failed(dart_dev_t *d)
{
    (void)d;
    return false;
}
int dart_map(dart_dev_t *d, uintptr_t iova, void *b, size_t l)
{
    (void)d;
    (void)iova;
    (void)b;
    (void)l;
    return 0;
}
bool dart_unmap_checked(dart_dev_t *d, uintptr_t iova, size_t l)
{
    (void)d;
    (void)iova;
    (void)l;
    return true;
}
/* No firmware address is translated in these cases: rtkit_access_remote() refuses them */
uint64_t ram_base;
u64 mem_size_actual;
u64 dart_iova_mask(dart_dev_t *d)
{
    (void)d;
    return ((u64)1 << 36) - 1;
}
void *dart_translate_silent(dart_dev_t *d, uintptr_t iova)
{
    (void)d;
    (void)iova;
    return NULL;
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
void *dart_translate_range(dart_dev_t *d, uintptr_t iova, size_t l)
{
    (void)d;
    (void)iova;
    (void)l;
    return NULL;
}
u64 iova_alloc(iova_domain_t *i, size_t sz)
{
    (void)i;
    (void)sz;
    return 0x100000UL * (dma_next + 1);
}
void iova_free(iova_domain_t *i, u64 a, size_t sz)
{
    (void)i;
    (void)a;
    (void)sz;
}
bool sart_add_allowed_region(sart_dev_t *s, void *p, size_t sz)
{
    (void)s;
    (void)p;
    (void)sz;
    return true;
}
bool sart_remove_allowed_region(sart_dev_t *s, void *p, size_t sz)
{
    (void)s;
    (void)p;
    (void)sz;
    return true;
}
bool sart_covers(sart_dev_t *s, u64 p, size_t sz)
{
    (void)s;
    return p >= fw.sart_base && sz <= fw.sart_size && p - fw.sart_base <= fw.sart_size - sz;
}
