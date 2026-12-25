/* SPDX-License-Identifier: MIT */
/* Host ASan/UBSan regression test for src/afk.c RX bounds, TX bounds, and endpoint lifecycle. */

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Override calloc inside afk.c so we can test OOM paths deterministically. */
static int fail_calloc_after = -1;
static void *test_calloc(size_t nmemb, size_t size)
{
    if (fail_calloc_after == 0)
        return NULL;
    if (fail_calloc_after > 0)
        fail_calloc_after--;
    return calloc(nmemb, size);
}

#define calloc(n, s) test_calloc((n), (s))
#include "afk.c"
#undef calloc

/* Mock RTKit & DCP parser state */
static struct rtkit_message rx_queue[16];
static size_t rx_head, rx_tail;
static int rtkit_send_fail_on = -1;
static int rtkit_send_count;
static int rtkit_alloc_count;
static int rtkit_free_count;
static int rtkit_live_bufs;
static void *rtkit_tracked_bufs[16];
static struct epic_cmd *reuse_reply_on_ack;

static void cleanup_retained_bufs(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(rtkit_tracked_bufs); i++) {
        if (rtkit_tracked_bufs[i]) {
            free(rtkit_tracked_bufs[i]);
            rtkit_tracked_bufs[i] = NULL;
        }
    }
}

static void reset_mocks(void)
{
    cleanup_retained_bufs();
    rx_head = rx_tail = 0;
    rtkit_send_fail_on = -1;
    rtkit_send_count = 0;
    rtkit_alloc_count = 0;
    rtkit_free_count = 0;
    rtkit_live_bufs = 0;
    fail_calloc_after = -1;
    reuse_reply_on_ack = NULL;
}

static void push_rtkit_msg(u8 ep, u64 msg)
{
    assert(rx_tail < ARRAY_SIZE(rx_queue));
    rx_queue[rx_tail].ep = ep;
    rx_queue[rx_tail].msg = msg;
    rx_tail++;
}

bool rtkit_start_ep(rtkit_dev_t *rtk, u8 ep)
{
    (void)rtk;
    (void)ep;
    return true;
}

bool rtkit_can_recv(rtkit_dev_t *rtk)
{
    (void)rtk;
    return rx_head < rx_tail;
}

int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg)
{
    (void)rtk;
    if (rx_head >= rx_tail)
        return 0;
    *msg = rx_queue[rx_head++];
    return 1;
}

bool rtkit_send(rtkit_dev_t *rtk, const struct rtkit_message *msg)
{
    (void)rtk;
    (void)msg;
    if (rtkit_send_fail_on == rtkit_send_count) {
        rtkit_send_count++;
        return false;
    }
    rtkit_send_count++;
    return true;
}

bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz)
{
    (void)rtk;
    if (!sz)
        return false;
    bfr->bfr = calloc(1, sz);
    if (!bfr->bfr)
        return false;
    bfr->sz = sz;
    bfr->dva = (u64)(uintptr_t)bfr->bfr;
    bfr->owned = true;
    bool tracked = false;
    for (size_t i = 0; i < ARRAY_SIZE(rtkit_tracked_bufs); i++) {
        if (!rtkit_tracked_bufs[i]) {
            rtkit_tracked_bufs[i] = bfr->bfr;
            tracked = true;
            break;
        }
    }
    assert(tracked);
    rtkit_alloc_count++;
    rtkit_live_bufs++;
    return true;
}

bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr)
{
    (void)rtk;
    if (!bfr || !bfr->bfr)
        return true;
    for (size_t i = 0; i < ARRAY_SIZE(rtkit_tracked_bufs); i++) {
        if (rtkit_tracked_bufs[i] == bfr->bfr) {
            rtkit_tracked_bufs[i] = NULL;
            break;
        }
    }
    free(bfr->bfr);
    bfr->bfr = NULL;
    bfr->dva = 0;
    bfr->sz = 0;
    bfr->owned = false;
    rtkit_free_count++;
    rtkit_live_bufs--;
    return true;
}

u32 rtkit_get_timeout(rtkit_dev_t *rtk)
{
    (void)rtk;
    return 1000;
}

bool rtkit_access_remote(rtkit_dev_t *rtk, u64 dva, void *buf, size_t size, bool write)
{
    (void)rtk;
    (void)dva;
    (void)buf;
    (void)size;
    (void)write;
    return false;
}

void hexdump(const void *d, size_t len)
{
    (void)d;
    (void)len;
}

u64 timeout_calculate(u32 usec)
{
    return usec;
}

bool timeout_expired(u64 timeout)
{
    (void)timeout;
    return false;
}

u64 get_ticks(void)
{
    return 0;
}

u64 ticks_to_usecs(u64 ticks)
{
    return ticks;
}

/* Once a command is sent, the next dma_mb() is the one afk_epic_rx_ack() issues to order its
 * reads of the entry before the rptr update. Model an IOP that reuses the entry right after. */
void dma_mb(void)
{
    if (reuse_reply_on_ack && rtkit_send_count > 0)
        reuse_reply_on_ack->retcode = 0;
}

void dc_cvac_range(void *addr, size_t size)
{
    (void)addr;
    (void)size;
}

void dc_ivac_range(void *addr, size_t size)
{
    (void)addr;
    (void)size;
}

int parse(void *blob, size_t size, struct dcp_parse_ctx *ctx)
{
    (void)blob;
    (void)size;
    (void)ctx;
    return -1;
}

int parse_epic_service_init(struct dcp_parse_ctx *ctx, char **name, char **eclass, s64 *unit)
{
    (void)ctx;
    (void)name;
    (void)eclass;
    (void)unit;
    return -1;
}

/* Helper to build a synthetic EPIC endpoint with in-memory TX/RX rings. */
struct fake_ep_env {
    rtkit_dev_t rtk;
    afk_epic_t afk;
    afk_epic_ep_t epic;
    u32 rx_rptr;
    u32 rx_wptr;
    u32 tx_rptr;
    u32 tx_wptr;
    u8 rx_ring[4096];
    u8 tx_ring[4096];
    u8 tx_oob[256];
    u8 rx_oob[256];
};

static void init_fake_ep(struct fake_ep_env *env)
{
    memset(env, 0, sizeof(*env));
    env->afk.rtk = &env->rtk;
    env->afk.endpoint[0] = &env->epic;
    env->epic.afk = &env->afk;
    env->epic.ep = 0x20;
    env->epic.started = true;

    env->epic.rx.ready = true;
    env->epic.rx.rptr = &env->rx_rptr;
    env->epic.rx.wptr = &env->rx_wptr;
    env->epic.rx.buf = env->rx_ring;
    env->epic.rx.bufsz = sizeof(env->rx_ring);
    env->epic.rx.block_size = 64;

    env->epic.tx.ready = true;
    env->epic.tx.rptr = &env->tx_rptr;
    env->epic.tx.wptr = &env->tx_wptr;
    env->epic.tx.buf = env->tx_ring;
    env->epic.tx.bufsz = sizeof(env->tx_ring);
    env->epic.tx.block_size = 64;

    env->epic.txbuf.bfr = env->tx_oob;
    env->epic.txbuf.dva = 0x10000;
    env->epic.txbuf.sz = sizeof(env->tx_oob);

    env->epic.rxbuf.bfr = env->rx_oob;
    env->epic.rxbuf.dva = 0x20000;
    env->epic.rxbuf.sz = sizeof(env->rx_oob);
}

static void enqueue_rx_qe(struct fake_ep_env *env, u32 channel, u32 type, const void *payload,
                          u32 payload_size)
{
    u32 wptr = env->rx_wptr;
    struct afk_qe *qe = (void *)(env->rx_ring + wptr);

    qe->magic = QE_MAGIC;
    qe->size = payload_size;
    qe->channel = channel;
    qe->type = type;
    if (payload && payload_size)
        memcpy(qe->data, payload, payload_size);

    wptr = ALIGN_UP(wptr + sizeof(*qe) + payload_size, env->epic.rx.block_size);
    if (wptr == env->epic.rx.bufsz)
        wptr = 0;
    env->rx_wptr = wptr;
}

static bool std_service_called;
static u32 std_service_channel;
static u32 rptr_during_std_service;
static u32 expected_rptr_during_std_service;

static int mock_std_service_call(afk_epic_service_t *service, u32 idx, const void *data,
                                 size_t data_size, void *reply, size_t reply_size)
{
    (void)idx;
    (void)data;
    (void)data_size;
    (void)reply;
    (void)reply_size;
    std_service_called = true;
    std_service_channel = service->channel;
    rptr_during_std_service = *service->epic->rx.rptr;
    return 0;
}

static const afk_epic_service_ops_t mock_service_ops = {
    .name = "mock",
    .call = mock_std_service_call,
};

static void test_short_notify_message(void)
{
    struct fake_ep_env env;
    u8 short_buf[8] = {0};

    reset_mocks();
    init_fake_ep(&env);

    /* Place a short (< 40 bytes) message at the very end of the RX ring so an OOB read
     * of epic_hdr + epic_sub_hdr would read past env.rx_ring under ASan, or underflow
     * payload_size if sub happens to match CAT_NOTIFY/SUBTYPE_STD_SERVICE. */
    env.rx_rptr = sizeof(env.rx_ring) - 64;
    env.rx_wptr = env.rx_rptr;

    /* Pre-fill bytes just after the 8-byte payload with CAT_NOTIFY / SUBTYPE_STD_SERVICE */
    struct afk_qe *qe = (void *)(env.rx_ring + env.rx_rptr);
    struct epic_sub_hdr *fake_sub = (void *)(qe->data + sizeof(struct epic_hdr));
    fake_sub->category = CAT_NOTIFY;
    fake_sub->type = SUBTYPE_STD_SERVICE;

    env.epic.num_channels = 1;
    env.epic.services[0].enabled = true;
    env.epic.services[0].channel = 1;
    env.epic.services[0].ops = &mock_service_ops;
    env.epic.services[0].epic = &env.epic;
    std_service_called = false;

    enqueue_rx_qe(&env, 1, TYPE_NOTIFY, short_buf, sizeof(short_buf));

    afk_epic_notify_handler(&env.epic);

    if (std_service_called) {
        fprintf(stderr, "FAIL: short notify message invoked std service handler (underflow)\n");
        exit(1);
    }
    if (env.rx_rptr != env.rx_wptr) {
        fprintf(stderr, "FAIL: short notify message was not acknowledged\n");
        exit(1);
    }
}

static void test_command_short_messages_and_rx_ack_order(void)
{
    struct fake_ep_env env;
    u8 tx[16] = {1, 2, 3, 4};
    u8 rx[32] = {0};
    size_t rxsize;

    /* 1. Short message (< epic_hdr + epic_sub_hdr) during afk_epic_command() */
    reset_mocks();
    init_fake_ep(&env);
    u8 short_buf[8] = {0};
    enqueue_rx_qe(&env, 1, TYPE_REPLY, short_buf, sizeof(short_buf));
    rxsize = sizeof(rx);
    if (afk_epic_command(&env.epic, 1, 0x10, tx, sizeof(tx), rx, &rxsize) != -1) {
        fprintf(stderr, "FAIL: afk_epic_command did not reject <40-byte RX message\n");
        exit(1);
    }
    assert(env.rx_rptr == env.rx_wptr);

    /* 2. Short CAT_REPLY (< epic_hdr + epic_sub_hdr + epic_cmd) */
    reset_mocks();
    init_fake_ep(&env);
    struct {
        struct epic_hdr hdr;
        struct epic_sub_hdr sub;
        u32 partial;
    } PACKED short_reply;
    memset(&short_reply, 0, sizeof(short_reply));
    short_reply.hdr.version = 2;
    short_reply.sub.category = CAT_REPLY;
    short_reply.sub.type = 0x10;
    enqueue_rx_qe(&env, 1, TYPE_REPLY, &short_reply, sizeof(short_reply));
    rxsize = sizeof(rx);
    if (afk_epic_command(&env.epic, 1, 0x10, tx, sizeof(tx), rx, &rxsize) != -1) {
        fprintf(stderr, "FAIL: afk_epic_command did not reject truncated CAT_REPLY\n");
        exit(1);
    }
    assert(env.rx_rptr == env.rx_wptr);

    /* 3. Oversized rcmd->rxlen (> *rxsize) must return -1 cleanly, not assert/overflow */
    reset_mocks();
    init_fake_ep(&env);
    struct {
        struct epic_hdr hdr;
        struct epic_sub_hdr sub;
        struct epic_cmd cmd;
    } PACKED big_reply;
    memset(&big_reply, 0, sizeof(big_reply));
    big_reply.hdr.version = 2;
    big_reply.sub.category = CAT_REPLY;
    big_reply.sub.type = 0x10;
    big_reply.cmd.retcode = 0;
    big_reply.cmd.rxbuf = env.epic.rxbuf.dva;
    big_reply.cmd.rxlen = 128;
    enqueue_rx_qe(&env, 1, TYPE_REPLY, &big_reply, sizeof(big_reply));
    rxsize = sizeof(rx); /* 32 < 128 */
    if (afk_epic_command(&env.epic, 1, 0x10, tx, sizeof(tx), rx, &rxsize) != -1) {
        fprintf(stderr, "FAIL: afk_epic_command did not reject oversized rxlen\n");
        exit(1);
    }
    assert(env.rx_rptr == env.rx_wptr);

    /* 4. STD_SERVICE during afk_epic_command() must NOT ack RX before service->ops->call() */
    reset_mocks();
    init_fake_ep(&env);
    env.epic.num_channels = 1;
    env.epic.services[0].enabled = true;
    env.epic.services[0].channel = 1;
    env.epic.services[0].ops = &mock_service_ops;
    env.epic.services[0].epic = &env.epic;

    struct {
        struct epic_hdr hdr;
        struct epic_sub_hdr sub;
        struct epic_std_service_ap_call call;
        u8 body[8];
    } PACKED notify_msg;
    memset(&notify_msg, 0, sizeof(notify_msg));
    notify_msg.hdr.version = 2;
    notify_msg.sub.category = CAT_NOTIFY;
    notify_msg.sub.type = SUBTYPE_STD_SERVICE;
    notify_msg.sub.seq = 7;
    notify_msg.call.type = 1;
    notify_msg.call.len = sizeof(notify_msg.body);

    expected_rptr_during_std_service = env.rx_rptr;
    std_service_called = false;
    rptr_during_std_service = 0xffffffff;
    enqueue_rx_qe(&env, 1, TYPE_NOTIFY, &notify_msg, sizeof(notify_msg));

    /* Followed by a normal valid reply */
    big_reply.cmd.rxlen = 16;
    enqueue_rx_qe(&env, 1, TYPE_REPLY, &big_reply, sizeof(big_reply));

    rxsize = sizeof(rx);
    assert(afk_epic_command(&env.epic, 1, 0x10, tx, sizeof(tx), rx, &rxsize) == 0);
    assert(std_service_called);
    if (rptr_during_std_service != expected_rptr_during_std_service) {
        fprintf(stderr,
                "FAIL: afk_epic_command acked RX ring (rptr=%u) before std_service call (was %u)\n",
                rptr_during_std_service, expected_rptr_during_std_service);
        exit(1);
    }
    assert(env.rx_rptr == env.rx_wptr);
}

static void test_command_error_survives_entry_reuse(void)
{
    struct fake_ep_env env;
    u8 tx[16] = {0};
    struct {
        struct epic_hdr hdr;
        struct epic_sub_hdr sub;
        struct epic_cmd cmd;
    } PACKED reply;

    reset_mocks();
    init_fake_ep(&env);
    memset(&reply, 0, sizeof(reply));
    reply.hdr.version = 2;
    reply.sub.category = CAT_REPLY;
    reply.sub.type = 0x10;
    reply.cmd.retcode = 0xe00002bc; /* kIOReturnError */
    enqueue_rx_qe(&env, 1, TYPE_REPLY, &reply, sizeof(reply));

    struct afk_qe *qe = (void *)env.rx_ring;
    reuse_reply_on_ack = (void *)(qe->data + sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr));

    int ret = afk_epic_command(&env.epic, 1, 0x10, tx, sizeof(tx), NULL, NULL);
    assert(reuse_reply_on_ack->retcode == 0);
    if (ret != (int)0xe00002bc) {
        fprintf(stderr, "FAIL: afk_epic_command read retcode after the ack (returned %#x)\n", ret);
        exit(1);
    }
    assert(env.rx_rptr == env.rx_wptr);
}

static void test_command_routes_std_service_by_message_channel(void)
{
    struct fake_ep_env env;
    u8 tx[16] = {0};
    struct {
        struct epic_hdr hdr;
        struct epic_sub_hdr sub;
        struct epic_std_service_ap_call call;
        u8 body[8];
    } PACKED notify;
    struct {
        struct epic_hdr hdr;
        struct epic_sub_hdr sub;
        struct epic_cmd cmd;
    } PACKED reply;

    reset_mocks();
    init_fake_ep(&env);
    env.epic.num_channels = 2;
    for (u32 i = 0; i < 2; i++) {
        env.epic.services[i].enabled = true;
        env.epic.services[i].channel = i + 1;
        env.epic.services[i].ops = &mock_service_ops;
        env.epic.services[i].epic = &env.epic;
    }

    /* A call for channel 2 arrives while a command on channel 1 waits for its reply. */
    memset(&notify, 0, sizeof(notify));
    notify.hdr.version = 2;
    notify.sub.category = CAT_NOTIFY;
    notify.sub.type = SUBTYPE_STD_SERVICE;
    notify.call.len = sizeof(notify.body);
    enqueue_rx_qe(&env, 2, TYPE_NOTIFY, &notify, sizeof(notify));

    memset(&reply, 0, sizeof(reply));
    reply.hdr.version = 2;
    reply.sub.category = CAT_REPLY;
    reply.sub.type = 0x10;
    enqueue_rx_qe(&env, 1, TYPE_REPLY, &reply, sizeof(reply));

    std_service_channel = 0;
    assert(afk_epic_command(&env.epic, 1, 0x10, tx, sizeof(tx), NULL, NULL) == 0);

    struct afk_qe *cmd_qe = (void *)env.tx_ring;
    struct afk_qe *ack_qe =
        (void *)(env.tx_ring + ALIGN_UP(sizeof(*cmd_qe) + cmd_qe->size, env.epic.tx.block_size));
    assert(ack_qe->magic == QE_MAGIC && ack_qe->type == TYPE_NOTIFY_ACK);
    if (std_service_channel != 2 || ack_qe->channel != 2) {
        fprintf(stderr,
                "FAIL: std service call for channel 2 went to service %u, ack to channel %u\n",
                std_service_channel, ack_qe->channel);
        exit(1);
    }
}

static void test_std_service_oom_no_crash_or_leak(void)
{
    struct fake_ep_env env;
    struct {
        struct epic_std_service_ap_call call;
        u8 body[8];
    } PACKED payload;

    reset_mocks();
    init_fake_ep(&env);
    env.epic.num_channels = 1;
    env.epic.services[0].enabled = true;
    env.epic.services[0].channel = 1;
    env.epic.services[0].ops = &mock_service_ops;
    env.epic.services[0].epic = &env.epic;

    memset(&payload, 0, sizeof(payload));
    payload.call.type = 1;
    payload.call.len = sizeof(payload.body);

    /* Let reply calloc succeed (call 0), fail msg calloc (call 1). */
    fail_calloc_after = 1;
    int ret = afk_epic_handle_std_service(&env.epic, 1, CAT_NOTIFY, 1, &payload, sizeof(payload));
    fail_calloc_after = -1;
    if (ret != -1) {
        fprintf(stderr, "FAIL: afk_epic_handle_std_service did not fail cleanly on OOM\n");
        exit(1);
    }
}

static void test_tx_ring_bounds(void)
{
    struct fake_ep_env env;
    u8 data[16] = {0xaa};

    /* 1. Unready TX ring */
    reset_mocks();
    init_fake_ep(&env);
    env.epic.tx.ready = false;
    if (afk_epic_tx(&env.epic, 1, TYPE_COMMAND, data, sizeof(data)) != -1) {
        fprintf(stderr, "FAIL: afk_epic_tx accepted unready ring\n");
        exit(1);
    }

    /* 2. Out-of-bounds wptr */
    reset_mocks();
    init_fake_ep(&env);
    env.tx_wptr = sizeof(env.tx_ring) + 128;
    if (afk_epic_tx(&env.epic, 1, TYPE_COMMAND, data, sizeof(data)) != -1) {
        fprintf(stderr, "FAIL: afk_epic_tx accepted out-of-bounds wptr\n");
        exit(1);
    }

    /* 3. Unaligned rptr / wptr */
    reset_mocks();
    init_fake_ep(&env);
    env.tx_wptr = 1;
    if (afk_epic_tx(&env.epic, 1, TYPE_COMMAND, data, sizeof(data)) != -1) {
        fprintf(stderr, "FAIL: afk_epic_tx accepted unaligned wptr\n");
        exit(1);
    }

    reset_mocks();
    init_fake_ep(&env);
    env.tx_rptr = sizeof(env.tx_ring);
    if (afk_epic_tx(&env.epic, 1, TYPE_COMMAND, data, sizeof(data)) != -1) {
        fprintf(stderr, "FAIL: afk_epic_tx accepted out-of-bounds rptr\n");
        exit(1);
    }
}

static void test_start_ep_bounds_and_getbuf_lifecycle(void)
{
    rtkit_dev_t rtk;
    afk_epic_t afk;

    /* 1. Out-of-range endpoint IDs must be rejected without OOB array access */
    reset_mocks();
    memset(&afk, 0, sizeof(afk));
    afk.rtk = &rtk;
    if (afk_epic_start_ep(&afk, 0x1f, NULL, false) != NULL ||
        afk_epic_start_ep(&afk, 0x30, NULL, false) != NULL ||
        afk_epic_start_ep(&afk, -1, NULL, false) != NULL) {
        fprintf(stderr, "FAIL: afk_epic_start_ep accepted out-of-range endpoint\n");
        exit(1);
    }

    /* 2. Duplicate RBEP_GETBUF must fail without allocating a second buffer or
     * unmapping the already-ACKed buffer while the IOP may still DMA into it */
    reset_mocks();
    memset(&afk, 0, sizeof(afk));
    afk.rtk = &rtk;
    u64 getbuf_msg = FIELD_PREP(RBEP_TYPE, RBEP_GETBUF) | FIELD_PREP(GETBUF_SIZE, 2) |
                     FIELD_PREP(GETBUF_TAG, 1);
    push_rtkit_msg(0x20, getbuf_msg);
    push_rtkit_msg(0x20, getbuf_msg);
    afk_epic_ep_t *ep = afk_epic_start_ep(&afk, 0x20, NULL, false);
    if (ep != NULL || rtkit_alloc_count != 1 || rtkit_free_count != 0 || rtkit_live_bufs != 1 ||
        afk.endpoint[0] != NULL) {
        fprintf(stderr,
                "FAIL: duplicate RBEP_GETBUF mishandled (ep=%p alloc=%d free=%d live=%d)\n",
                (void *)ep, rtkit_alloc_count, rtkit_free_count, rtkit_live_bufs);
        exit(1);
    }

    /* 3. Init failure after RBEP_GETBUF_ACK (wrong tag in RBEP_INIT_RX) must keep
     * the published epic->buf mapped rather than unmapping it under a running IOP */
    reset_mocks();
    memset(&afk, 0, sizeof(afk));
    afk.rtk = &rtk;
    push_rtkit_msg(0x20, getbuf_msg);
    push_rtkit_msg(0x20, FIELD_PREP(RBEP_TYPE, RBEP_INIT_RX) | FIELD_PREP(INITRB_OFFSET, 0) |
                             FIELD_PREP(INITRB_SIZE, 1) | FIELD_PREP(INITRB_TAG, 99));
    ep = afk_epic_start_ep(&afk, 0x20, NULL, false);
    if (ep != NULL || rtkit_alloc_count != 1 || rtkit_free_count != 0 || rtkit_live_bufs != 1 ||
        afk.endpoint[0] != NULL) {
        fprintf(stderr,
                "FAIL: post-ACK init error mishandled epic->buf (alloc=%d free=%d live=%d)\n",
                rtkit_alloc_count, rtkit_free_count, rtkit_live_bufs);
        exit(1);
    }

    /* 4. rtkit_send failure on RBEP_GETBUF_ACK (pre-ACK) must free epic->buf */
    reset_mocks();
    memset(&afk, 0, sizeof(afk));
    afk.rtk = &rtk;
    rtkit_send_fail_on = 1; /* 0 = RBEP_INIT, 1 = RBEP_GETBUF_ACK */
    push_rtkit_msg(0x20, getbuf_msg);
    ep = afk_epic_start_ep(&afk, 0x20, NULL, false);
    if (ep != NULL || rtkit_alloc_count != 1 || rtkit_free_count != 1 || rtkit_live_bufs != 0 ||
        afk.endpoint[0] != NULL) {
        fprintf(stderr,
                "FAIL: failed RBEP_GETBUF_ACK mishandled epic->buf (alloc=%d free=%d live=%d)\n",
                rtkit_alloc_count, rtkit_free_count, rtkit_live_bufs);
        exit(1);
    }

    cleanup_retained_bufs();
}

int main(void)
{
    test_short_notify_message();
    test_command_short_messages_and_rx_ack_order();
    test_command_error_survives_entry_reuse();
    test_command_routes_std_service_by_message_channel();
    test_std_service_oom_no_crash_or_leak();
    test_tx_ring_bounds();
    test_start_ep_bounds_and_getbuf_lifecycle();
    printf("afk_bounds_host: all checks passed\n");
    return 0;
}
