/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "afk.h"
#include "assert.h"
#include "malloc.h"
#include "memory.h"
#include "string.h"
#include "utils.h"

#include "dcp/parser.h"

struct afk_rb {
    bool ready;
    volatile u32 *rptr;
    volatile u32 *wptr;
    void *buf;
    size_t bufsz;
    size_t block_size;
};

enum EPICType {
    TYPE_NOTIFY = 0,
    TYPE_COMMAND = 3,
    TYPE_REPLY = 4,
    TYPE_NOTIFY_ACK = 8,
};

enum EPICCategory {
    CAT_REPORT = 0x00,
    CAT_NOTIFY = 0x10,
    CAT_REPLY = 0x20,
    CAT_COMMAND = 0x30,
};

struct afk_qe {
    u32 magic;
    u32 size;
    u32 channel;
    u32 type;
    u8 data[];
};

struct epic_hdr {
    u8 version;
    u16 seq;
    u8 _pad;
    u32 unk;
    u64 timestamp;
} PACKED;

struct epic_sub_hdr {
    u32 length;
    u8 version;
    u8 category;
    u16 type;
    u64 timestamp;
    u16 seq;
    u8 unk;
    u8 flags;
    u32 inline_len;
} PACKED;

struct epic_announce {
    char name[32];
    u8 props[];
} PACKED;

struct epic_cmd {
    u32 retcode;
    u64 rxbuf;
    u64 txbuf;
    u32 rxlen;
    u32 txlen;
    u8 rxcookie;
    u8 txcookie;
} PACKED;

/* AFKEPV2, as used by the T8152 display firmware. These headers replace
 * epic_hdr/epic_sub_hdr; neither the sequence nor reserved bytes are a version.
 */
struct afkv2_hdr {
    u8 seq;
    u8 reserved;
    u16 interface;
    u32 length;
} PACKED;

struct afkv2_msg {
    u64 token;
    u8 type;
    u8 category;
    u8 flags;
    u8 reserved[5];
} PACKED;

struct afkv2_cmd {
    u8 flags;
    u8 id;
    u16 reserved;
    u32 value; /* command: response capacity; response: IOReturn */
} PACKED;

struct afkv2_oob {
    u64 rxbuf;
    u64 txbuf;
    u32 rxlen;
    u32 txlen;
} PACKED;

struct afkv2_service_call {
    u16 reserved;
    u16 group;
    u32 command;
    u32 length;
    u32 magic;
    u8 padding[48];
} PACKED;

enum {
    AFKV2_REPORT = 0,
    AFKV2_COMMAND = 1,
    AFKV2_RESPONSE = 2,
    AFKV2_PUBLISH = 0x11,
    AFKV2_OPEN = 0x12,
};

struct afk_epic {
    rtkit_dev_t *rtk;

    afk_epic_ep_t *endpoint[0x10];
};

#define AFK_MAX_CHANNEL 8

struct afk_epic_ep {
    int ep;
    afk_epic_t *afk;

    struct rtkit_buffer buf;
    u16 tag;

    struct afk_rb tx;
    struct afk_rb rx;

    struct rtkit_buffer txbuf;
    struct rtkit_buffer rxbuf;

    bool started;
    bool afkv2;
    u8 command_id;
    u16 seq;

    u32 num_channels;

    const afk_epic_service_ops_t *ops;
    afk_epic_service_t services[AFK_MAX_CHANNEL];

    void (*recv_handler)(afk_epic_ep_t *epic);
};

enum RBEP_MSG {
    RBEP_INIT = 0x80,
    RBEP_INIT_ACK = 0xa0,
    RBEP_GETBUF = 0x89,
    RBEP_GETBUF_ACK = 0xa1,
    RBEP_INIT_TX = 0x8a,
    RBEP_INIT_RX = 0x8b,
    RBEP_START = 0xa3,
    RBEP_START_ACK = 0x86,
    RBEP_SEND = 0xa2,
    RBEP_RECV = 0x85,
    RBEP_SHUTDOWN = 0xc0,
    RBEP_SHUTDOWN_ACK = 0xc1,
};

#define BLOCK_SHIFT 6
#define QE_MAGIC    ' POI'

#define RBEP_TYPE GENMASK(63, 48)

#define GETBUF_SIZE    GENMASK(31, 16)
#define GETBUF_TAG     GENMASK(15, 0)
#define GETBUF_ACK_DVA GENMASK(47, 0)

#define INITRB_OFFSET GENMASK(47, 32)
#define INITRB_SIZE   GENMASK(31, 16)
#define INITRB_TAG    GENMASK(15, 0)

#define SEND_WPTR GENMASK(31, 0)

#define EPIC_DATA_READY 13

/*
 * A wait with no bound that has not ended after a second says so, then every five seconds.
 * The report only says where the wait is; the wait itself is unchanged.
 */
#define AFK_WAIT_REPORT_FIRST_US (1 * USEC_PER_SEC)
#define AFK_WAIT_REPORT_EVERY_US (5 * USEC_PER_SEC)

struct afk_wait_report {
    u64 next;
    u32 seconds;
};

static void afk_wait_report_start(struct afk_wait_report *report)
{
    report->next = timeout_calculate(AFK_WAIT_REPORT_FIRST_US);
    report->seconds = AFK_WAIT_REPORT_FIRST_US / USEC_PER_SEC;
}

/* Whether the wait is to be reported now; @seconds is then about how long it has gone on. */
static bool afk_wait_report_due(struct afk_wait_report *report, u32 *seconds)
{
    if (!timeout_expired(report->next))
        return false;
    *seconds = report->seconds;
    report->seconds += AFK_WAIT_REPORT_EVERY_US / USEC_PER_SEC;
    report->next = timeout_calculate(AFK_WAIT_REPORT_EVERY_US);
    return true;
}

bool afk_rb_init(afk_epic_ep_t *epic, struct afk_rb *rb, u64 base, u64 size)
{
    if (base > epic->buf.sz || size > epic->buf.sz - base || size < 4 * 0x40) {
        printf("AFK: ring buffer outside allocated region\n");
        return false;
    }
    dma_rmb();
    void *hdr = epic->buf.bfr + base;
    u32 bufsz = *(volatile u32 *)hdr;
    /* AFKRingBuf in proxyclient already supports variable cache-line blocks.
     * Three blocks hold size, read pointer and write pointer respectively. */
    if (!bufsz || bufsz >= size || (size - bufsz) % 3) {
        printf("AFK: invalid ring buffer sizes (data %#x, total %#lx)\n", bufsz, size);
        return false;
    }
    size_t block = (size - bufsz) / 3;
    if (block < 0x40 || (block & (block - 1)) || bufsz % block) {
        printf("AFK: invalid ring block size %#lx (data %#x, total %#lx)\n", block, bufsz, size);
        return false;
    }
    rb->rptr = hdr + block;
    rb->wptr = hdr + 2 * block;
    if (*rb->rptr >= bufsz || *rb->wptr >= bufsz || *rb->rptr % block || *rb->wptr % block) {
        printf("AFK: invalid initial ring pointers\n");
        return false;
    }

    rb->buf = hdr + 3 * block;
    rb->bufsz = bufsz;
    rb->block_size = block;
    rb->ready = true;
    if (block != 0x40)
        printf("AFK: adopted %#lx-byte ring blocks (data %#x, total %#lx)\n", block, bufsz, size);

    return true;
}

static int afk_epic_poll(afk_epic_t *afk, int endpoint, bool block)
{
    int ret;
    struct rtkit_message msg;

    u32 timeout_usec = rtkit_get_timeout(afk->rtk);
    u64 timeout = timeout_usec ? timeout_calculate(timeout_usec) : 0;
    struct afk_wait_report report;
    u32 seconds;

    if (block && !timeout)
        afk_wait_report_start(&report);
    while ((ret = rtkit_recv(afk->rtk, &msg)) == 0) {
        if (!block)
            break;
        if (timeout && timeout_expired(timeout)) {
            printf("EPIC: timed out waiting for endpoint %x\n", endpoint);
            return -1;
        }
        if (!timeout && afk_wait_report_due(&report, &seconds))
            printf("EPIC: no message from the IOP for %us, waiting on endpoint 0x%02x\n", seconds,
                   endpoint);
    }

    if (ret < 0) {
        printf("EPIC: rtkit_recv failed!\n");
        return ret;
    }

    if (ret == 0) {
        return 0;
    }

    if (msg.ep < 0x20 || msg.ep >= 0x30 || !afk->endpoint[msg.ep - 0x20]) {
        printf("EPIC: received message for unexpected endpoint 0x%02x\n", msg.ep);
        return 0;
    }

    afk_epic_ep_t *epic = afk->endpoint[msg.ep - 0x20];
    if (!epic) {
        printf("EPIC: received message for idle endpoint 0x%02x\n", msg.ep);
        return 0;
    }

    int type = FIELD_GET(RBEP_TYPE, msg.msg);
    u64 base, size, tag;
    switch (type) {
        case RBEP_INIT_ACK:
            break;

        case RBEP_GETBUF:
            if (epic->buf.bfr) {
                printf("EPIC: duplicate GETBUF for endpoint 0x%02x\n", epic->ep);
                return -1;
            }
            size = FIELD_GET(GETBUF_SIZE, msg.msg) << BLOCK_SHIFT;
            epic->tag = FIELD_GET(GETBUF_TAG, msg.msg);
            if (!rtkit_alloc_buffer(epic->afk->rtk, &epic->buf, size)) {
                printf("EPIC: failed to allocate buffer\n");
                return -1;
            }
            msg.msg = (FIELD_PREP(RBEP_TYPE, RBEP_GETBUF_ACK) |
                       FIELD_PREP(GETBUF_ACK_DVA, epic->buf.dva));
            if (!rtkit_send(epic->afk->rtk, &msg)) {
                printf("EPIC: failed to send buffer address\n");
                rtkit_free_buffer(epic->afk->rtk, &epic->buf);
                return -1;
            }
            break;

        case RBEP_INIT_TX:
        case RBEP_INIT_RX:
            base = FIELD_GET(INITRB_OFFSET, msg.msg) << BLOCK_SHIFT;
            size = FIELD_GET(INITRB_SIZE, msg.msg) << BLOCK_SHIFT;
            tag = FIELD_GET(INITRB_TAG, msg.msg);
            if (tag != epic->tag) {
                printf("EPIC: wrong tag (0x%x != 0x%lx)\n", epic->tag, tag);
                return -1;
            }

            struct afk_rb *rb;
            if (type == RBEP_INIT_RX)
                rb = &epic->rx;
            else
                rb = &epic->tx;

            if (!afk_rb_init(epic, rb, base, size))
                return -1;

            if (epic->rx.ready && epic->tx.ready) {
                msg.msg = FIELD_PREP(RBEP_TYPE, RBEP_START);
                if (!rtkit_send(epic->afk->rtk, &msg)) {
                    printf("EPIC: failed to send start\n");
                    return -1;
                }
            }
            break;

        case RBEP_RECV: {
            dma_rmb();
            struct afk_rb *rb = &epic->rx;
            if (rb->ready && *rb->rptr != *rb->wptr) {
                if (endpoint == epic->ep)
                    return EPIC_DATA_READY;
                else if (epic->recv_handler)
                    epic->recv_handler(epic);
            }
            break;
        }
        case RBEP_START_ACK:
            epic->started = true;
            break;

        case RBEP_SHUTDOWN_ACK:
            epic->started = false;
            break;

        default:
            printf("EPIC: received unknown message type 0x%x\n", type);
            return 0;
            break;
    }

    return 0;
}

static int afk_epic_rx(afk_epic_ep_t *epic, struct afk_qe **qe)
{
    struct afk_rb *rb = &epic->rx;
    dma_rmb();
    u32 rptr = *rb->rptr;
    if (rptr >= rb->bufsz || rptr % rb->block_size)
        return -1;
    struct afk_qe *hdr = rb->buf + rptr;

    if (hdr->magic != QE_MAGIC) {
        printf("EPIC: bad queue entry magic!\n");
        return -1;
    }

    if (hdr->size > rb->bufsz - sizeof(*hdr))
        return -1;

    if (sizeof(*hdr) + hdr->size > rb->bufsz - rptr) {
        rptr = 0;
        hdr = rb->buf + rptr;
        if (hdr->magic != QE_MAGIC || hdr->size > rb->bufsz - sizeof(*hdr)) {
            printf("EPIC: bad queue entry magic!\n");
            return -1;
        }
        *rb->rptr = rptr;
    }

    *qe = hdr;

    return 1;
}

static int afk_epic_tx(afk_epic_ep_t *epic, u32 channel, u32 type, void *data, size_t size)
{
    struct afk_rb *rb = &epic->tx;

    if (!rb->ready || rb->bufsz < sizeof(struct afk_qe) || size > rb->bufsz - sizeof(struct afk_qe))
        return -1;

    dma_rmb();
    u32 rptr = *rb->rptr;
    u32 wptr = *rb->wptr;
    if (rptr >= rb->bufsz || wptr >= rb->bufsz || (rptr % rb->block_size) ||
        (wptr % rb->block_size))
        return -1;
    struct afk_qe *hdr = rb->buf + wptr;
    size_t buf_advance = ALIGN_UP(sizeof(struct afk_qe) + size, rb->block_size);

    if (wptr < rptr && buf_advance >= rptr - wptr)
        goto buffer_full;
    if (wptr >= rptr) {
        bool fits_above_wptr =
            (buf_advance < rb->bufsz - wptr) || (buf_advance == rb->bufsz - wptr && rptr != 0);

        if (!fits_above_wptr && buf_advance >= rptr)
            goto buffer_full;
    }

    hdr->magic = QE_MAGIC;
    hdr->channel = channel;
    hdr->type = type;
    hdr->size = size;

    wptr += sizeof(struct afk_qe);

    if (size > rb->bufsz - wptr) {
        *(struct afk_qe *)rb->buf = *hdr;
        hdr = rb->buf;
        wptr = sizeof(struct afk_qe);
    }

    wptr += size;
    wptr = ALIGN_UP(wptr, rb->block_size);
    if (wptr >= rb->bufsz)
        wptr = 0;

    memcpy(hdr + 1, data, size);

    dma_mb();
    *rb->wptr = wptr;
    dma_wmb();

    struct rtkit_message msg = {
        epic->ep,
        FIELD_PREP(RBEP_TYPE, RBEP_SEND) | FIELD_PREP(SEND_WPTR, wptr),
    };

    if (!rtkit_send(epic->afk->rtk, &msg)) {
        printf("EPIC: failed to send TX WPTR message\n");
        return -1;
    }

    return 1;

buffer_full:
    printf("EPIC: TX ring buffer is full\n");
    return -1;
}

static void afk_epic_rx_ack(afk_epic_ep_t *epic)
{
    struct afk_rb *rb = &epic->rx;
    u32 rptr = *rb->rptr;
    struct afk_qe *hdr = rb->buf + rptr;

    if (hdr->magic != QE_MAGIC) {
        printf("EPIC: bad queue entry magic!\n");
    }

    dma_mb();

    rptr = ALIGN_UP(rptr + sizeof(*hdr) + hdr->size, rb->block_size);
    assert(rptr <= rb->bufsz);
    if (rptr == rb->bufsz)
        rptr = 0;
    *rb->rptr = rptr;
}

int afk_epic_work(afk_epic_t *afk, int endpoint)
{
    int i = 0;

    while (i < 0x10) {
        afk_epic_ep_t *cur = afk->endpoint[i++];
        if (cur) {
            struct afk_rb *rb = &cur->rx;
            if (rb->ready && *rb->rptr != *rb->wptr) {
                if (cur->ep == endpoint) {
                    return EPIC_DATA_READY;
                }
                if (cur->recv_handler)
                    cur->recv_handler(cur);
                else {
                    struct afk_qe *rmsg;
                    // will net block
                    int ret = afk_epic_rx(cur, &rmsg);
                    if (ret < 0) {
                        return ret;
                    }
                    dprintf("EPIC[0x%02x]: ignoring message type %d\n", cur->ep, rmsg->type);
                    afk_epic_rx_ack(cur);
                }
            }
        }
        if (rtkit_can_recv(afk->rtk)) {
            int ret = afk_epic_poll(afk, endpoint, false);
            if (ret < 0 || ret == EPIC_DATA_READY)
                return ret;
            i = 0;
            continue;
        }
    }

    return 0;
}

bool afk_epic_is_v2(const afk_epic_ep_t *epic)
{
    return epic->afkv2;
}

static afk_epic_service_t *afk_epic_find_service(afk_epic_ep_t *epic, u32 channel)
{
    for (u32 i = 0; i < epic->num_channels; i++)
        if (epic->services[i].enabled && epic->services[i].channel == channel)
            return &epic->services[i];

    return NULL;
}

struct epic_std_service_ap_call {
    u32 unk0;
    u32 unk1;
    u32 type;
    u32 len;
    u32 magic;
    u8 _unk[48];
} PACKED;

static int afk_epic_handle_std_service(afk_epic_ep_t *epic, int channel, u8 category, u16 sub_seq,
                                       void *payload, size_t payload_size)
{
    afk_epic_service_t *service = afk_epic_find_service(epic, channel);

    if (service && service->ops->call && category == CAT_NOTIFY) {
        struct epic_std_service_ap_call *call = payload;
        size_t call_size;
        void *reply;
        int ret;

        if (payload_size < sizeof(*call))
            return -1;

        call_size = call->len;
        if (payload_size < sizeof(*call) + call_size)
            return -1;

        if (!service->ops->call)
            return 0;
        reply = calloc(payload_size, 1);
        if (!reply)
            return -1;

        ret = service->ops->call(service, call->type, payload + sizeof(*call), call_size,
                                 reply + sizeof(*call), call_size);
        if (ret) {
            free(reply);
            return ret;
        }

        memcpy(reply, call, sizeof(*call));

        size_t tx_size = sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr) + payload_size;
        void *msg = calloc(tx_size, 1);
        if (!msg) {
            free(reply);
            return -1;
        }

        struct epic_hdr *hdr = msg;
        struct epic_sub_hdr *sub = msg + sizeof(struct epic_hdr);

        hdr->version = 2;
        hdr->seq = epic->seq++;

        sub->length = payload_size;
        sub->version = 4;
        sub->category = CAT_REPLY;
        sub->type = SUBTYPE_STD_SERVICE;
        sub->seq = sub_seq; // service->seq++;
        sub->flags = 0x08;
        sub->inline_len = payload_size - 4;

        memcpy(msg + sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr), reply, payload_size);

        afk_epic_tx(epic, channel, TYPE_NOTIFY_ACK, msg, tx_size);
        free(reply);
        free(msg);

        return 0;
    }

    dprintf("AFK: channel %d received unhandled standard service message: %x\n", channel, category);

    return -1;
}

static bool afkv2_decode(struct afk_qe *qe, struct afkv2_hdr **hdr, struct afkv2_msg **msg,
                         void **payload, size_t *size)
{
    if (qe->channel || qe->type || qe->size < sizeof(**hdr) + sizeof(**msg))
        return false;
    *hdr = (void *)qe->data;
    if ((*hdr)->length != qe->size - sizeof(**hdr))
        return false;
    *msg = (void *)(*hdr + 1);
    if ((*msg)->category > AFKV2_RESPONSE)
        return false;
    *payload = *msg + 1;
    *size = (*hdr)->length - sizeof(**msg);
    return true;
}

static int afkv2_open(afk_epic_ep_t *epic, u16 interface)
{
    struct {
        struct afkv2_hdr hdr;
        struct afkv2_msg msg;
    } PACKED packet = {
        .hdr = {.seq = epic->seq++, .interface = interface, .length = sizeof(struct afkv2_msg)},
        .msg = {.type = AFKV2_OPEN, .category = AFKV2_REPORT, .flags = 1},
    };
    return afk_epic_tx(epic, 0, 0, &packet, sizeof(packet));
}

static int afkv2_copy_response(afk_epic_ep_t *epic, void *payload, size_t size, u8 id, void *rxbuf,
                               size_t *rxsize)
{
    if (size < sizeof(struct afkv2_cmd))
        return -1;
    struct afkv2_cmd *cmd = payload;
    if (cmd->id != id || cmd->flags & ~1)
        return -1;
    if (cmd->value) {
        printf("AFKV2: command returned %#x\n", cmd->value);
        return (s32)cmd->value < 0 ? (s32)cmd->value : -1;
    }
    payload = cmd + 1;
    size -= sizeof(*cmd);
    if (cmd->flags & 1) {
        if (size < sizeof(struct afkv2_oob))
            return -1;
        struct afkv2_oob *oob = payload;
        payload = oob + 1;
        size -= sizeof(*oob);
        if (oob->rxlen) {
            if (oob->rxbuf != epic->rxbuf.dva || oob->rxlen > epic->rxbuf.sz)
                return -1;
            payload = epic->rxbuf.bfr;
            size = oob->rxlen;
            /* The IOP wrote it: drop any stale cached copy before reading */
            dc_ivac_range(payload, size);
            dma_rmb();
        }
    }
    if (size > (rxsize ? *rxsize : 0) || (size && !rxbuf))
        return -1;
    if (size)
        memcpy(rxbuf, payload, size);
    if (rxsize)
        *rxsize = size;
    return 0;
}

/* Complete a peer command this side does not take with kIOReturnUnsupported. The firmware
 * accepts an empty response; for OOB commands retain the descriptor addresses but return zero
 * bytes. Never map or dereference a firmware-supplied address merely to reject an operation. */
static int afkv2_reject_command(afk_epic_ep_t *epic, const struct afkv2_hdr *hdr,
                                const struct afkv2_msg *msg, const void *payload, size_t size)
{
    if (msg->category != AFKV2_COMMAND || !hdr->interface || size < sizeof(struct afkv2_cmd))
        return -1;
    const struct afkv2_cmd *cmd = payload;
    if (cmd->flags & ~1 || ((cmd->flags & 1) && size < sizeof(*cmd) + sizeof(struct afkv2_oob)))
        return -1;

    struct {
        struct afkv2_hdr hdr;
        struct afkv2_msg msg;
        struct afkv2_cmd cmd;
        struct afkv2_oob oob;
    } PACKED reply = {
        .hdr = {.seq = epic->seq++, .interface = hdr->interface},
        .msg = {.token = msg->token, .type = msg->type, .category = AFKV2_RESPONSE},
        .cmd = {.flags = cmd->flags, .id = cmd->id, .value = 0xe00002c7},
    };
    size_t length = sizeof(reply) - sizeof(reply.oob);
    if (cmd->flags & 1) {
        const struct afkv2_oob *oob = (const void *)(cmd + 1);
        reply.oob.rxbuf = oob->rxbuf;
        reply.oob.txbuf = oob->txbuf;
        length += sizeof(reply.oob);
    }
    reply.hdr.length = length - sizeof(reply.hdr);
    printf("AFKV2: rejecting callback interface %u type %#x id %u as unsupported\n", hdr->interface,
           msg->type, cmd->id);
    return afk_epic_tx(epic, 0, 0, &reply, length);
}

/*
 * The IOP's own service call to us with its request and reply in its buffers (flags bit 0): the
 * request at txbuf, the reply to rxbuf, each named with its length and bounded by the command's
 * capacity (value). Both buffers are the IOP's, mapped in its DART; each is used only when every
 * page of it lands in RAM, and nothing is mapped for it. The status goes back in the response's
 * value, with the descriptor; a failed call returns no bytes.
 */
#define AFKV2_OOB_MAX SZ_16K

static int afkv2_handle_oob_command(afk_epic_ep_t *epic, const struct afkv2_hdr *hdr,
                                    const struct afkv2_msg *msg, const void *payload, size_t size,
                                    afk_epic_service_t *service)
{
    const struct afkv2_cmd *cmd = payload;
    if (size != sizeof(*cmd) + sizeof(struct afkv2_oob))
        return afkv2_reject_command(epic, hdr, msg, payload, size);
    const struct afkv2_oob *oob = (const void *)(cmd + 1);
    rtkit_dev_t *rtk = epic->afk->rtk;

    if (oob->txlen < sizeof(struct afkv2_service_call) ||
        oob->rxlen < sizeof(struct afkv2_service_call) || oob->txlen > AFKV2_OOB_MAX ||
        oob->rxlen > AFKV2_OOB_MAX || oob->rxlen > cmd->value ||
        !rtkit_access_remote(rtk, oob->rxbuf, NULL, oob->rxlen, true))
        return afkv2_reject_command(epic, hdr, msg, payload, size);

    u8 *request = malloc(oob->txlen), *response = calloc(1, oob->rxlen);
    if (!request || !response) {
        free(request);
        free(response);
        return -1;
    }

    u32 status = 0xe00002c7; /* kIOReturnUnsupported */
    const struct afkv2_service_call *call = (const void *)request;
    if (!rtkit_access_remote(rtk, oob->txbuf, request, oob->txlen, false) ||
        call->magic != 0x69706378 || call->length != oob->txlen - sizeof(*call))
        goto reply;

    struct afkv2_service_call *rcall = (void *)response;
    memcpy(rcall, call, sizeof(*call));
    rcall->length = oob->rxlen - sizeof(*call);
    status = service->ops->call_v2(service, call->group, call->command, call + 1, call->length,
                                   rcall + 1, rcall->length);
    if (status)
        printf("AFKV2: service callback group %u command %u status %#x\n", call->group,
               call->command, status);
    else
        dprintf("AFKV2: service callback group %u command %u succeeded\n", call->group,
                call->command);
    if (!status && !rtkit_access_remote(rtk, oob->rxbuf, response, oob->rxlen, true))
        status = 0xe00002bc; /* kIOReturnError */

reply:;
    struct {
        struct afkv2_hdr hdr;
        struct afkv2_msg msg;
        struct afkv2_cmd cmd;
        struct afkv2_oob oob;
    } PACKED packet = {
        .hdr = {.seq = epic->seq++,
                .interface = hdr->interface,
                .length = sizeof(struct afkv2_msg) + sizeof(struct afkv2_cmd) + sizeof(*oob)},
        .msg = {.token = msg->token, .type = msg->type, .category = AFKV2_RESPONSE},
        .cmd = {.flags = 1, .id = cmd->id, .value = status},
        .oob = *oob,
    };
    if (status)
        packet.oob.rxlen = 0;
    int ret = afk_epic_tx(epic, 0, 0, &packet, sizeof(packet));
    free(request);
    free(response);
    return ret;
}

static int afkv2_handle_command(afk_epic_ep_t *epic, const struct afkv2_hdr *hdr,
                                const struct afkv2_msg *msg, const void *payload, size_t size)
{
    if (size < sizeof(struct afkv2_cmd) || msg->category != AFKV2_COMMAND)
        return -1;
    const struct afkv2_cmd *cmd = payload;
    afk_epic_service_t *service = afk_epic_find_service(epic, hdr->interface);
    if (msg->type != SUBTYPE_STD_SERVICE || !service || !service->ops->call_v2)
        return afkv2_reject_command(epic, hdr, msg, payload, size);
    if (cmd->flags == 1)
        return afkv2_handle_oob_command(epic, hdr, msg, payload, size, service);
    if (cmd->flags)
        return afkv2_reject_command(epic, hdr, msg, payload, size);

    /* Only the observed inline callback form is supported. Validate both
     * lengths before copying or dispatching; no peer DMA address is used. */
    size_t body_size = size - sizeof(*cmd);
    const struct afkv2_service_call *call = (const void *)(cmd + 1);
    if (body_size < sizeof(*call) + sizeof(u32) || cmd->value < body_size ||
        call->magic != 0x69706378 || call->length != body_size - sizeof(*call))
        return afkv2_reject_command(epic, hdr, msg, payload, size);

    size_t length = sizeof(*hdr) + sizeof(*msg) + size;
    u8 *reply = calloc(1, length);
    if (!reply)
        return -1;
    struct afkv2_hdr *rhdr = (void *)reply;
    struct afkv2_msg *rmsg = (void *)(rhdr + 1);
    struct afkv2_cmd *rcmd = (void *)(rmsg + 1);
    struct afkv2_service_call *rcall = (void *)(rcmd + 1);
    rhdr->seq = epic->seq++;
    rhdr->interface = hdr->interface;
    rhdr->length = length - sizeof(*rhdr);
    rmsg->token = msg->token;
    rmsg->type = msg->type;
    rmsg->category = AFKV2_RESPONSE;
    rcmd->id = cmd->id;
    memcpy(rcall, call, body_size);
    memset(rcall + 1, 0, sizeof(u32));
    u32 status = service->ops->call_v2(service, call->group, call->command, call + 1, call->length,
                                       rcall + 1, call->length);
    if (status)
        memcpy(rcall + 1, &status, sizeof(status));
    if (status)
        printf("AFKV2: service callback group %u command %u status %#x\n", call->group,
               call->command, status);
    else
        dprintf("AFKV2: service callback group %u command %u succeeded\n", call->group,
                call->command);
    int ret = afk_epic_tx(epic, 0, 0, reply, length);
    free(reply);
    return ret;
}

static int afkv2_command(afk_epic_ep_t *epic, int channel, u16 type, void *txbuf, size_t txsize,
                         void *rxbuf, size_t *rxsize)
{
    if (channel < 1 || channel > 0xffff || type > 0xff || txsize > epic->txbuf.sz ||
        (rxsize && *rxsize > epic->rxbuf.sz))
        return -1;
    struct {
        struct afkv2_hdr hdr;
        struct afkv2_msg msg;
        struct afkv2_cmd cmd;
        struct afkv2_oob oob;
    } PACKED packet = {
        .hdr = {.seq = epic->seq++,
                .interface = channel,
                .length =
                    sizeof(struct afkv2_msg) + sizeof(struct afkv2_cmd) + sizeof(struct afkv2_oob)},
        .msg = {.type = type, .category = AFKV2_COMMAND},
        .cmd = {.flags = 1, .id = epic->command_id++, .value = rxsize ? *rxsize : 0},
        .oob = {.rxbuf = rxsize && *rxsize ? epic->rxbuf.dva : 0,
                .txbuf = epic->txbuf.dva,
                .rxlen = rxsize ? *rxsize : 0,
                .txlen = txsize},
    };
    memcpy(epic->txbuf.bfr, txbuf, txsize);
    /* The IOP reads it from memory, not from this CPU's cache */
    dc_cvac_range(epic->txbuf.bfr, txsize);
    if (afk_epic_tx(epic, 0, 0, &packet, sizeof(packet)) < 0)
        return -1;
    u32 usec = rtkit_get_timeout(epic->afk->rtk);
    u64 deadline = timeout_calculate(usec ? usec : 2000000);
    while (!timeout_expired(deadline)) {
        int ret = afk_epic_work(epic->afk, epic->ep);
        if (ret < 0)
            return ret;
        if (ret != EPIC_DATA_READY)
            continue;
        struct afk_qe *qe;
        if (afk_epic_rx(epic, &qe) < 0)
            return -1;
        struct afkv2_hdr *hdr;
        struct afkv2_msg *msg;
        void *payload;
        size_t size;
        if (!afkv2_decode(qe, &hdr, &msg, &payload, &size)) {
            afk_epic_rx_ack(epic);
            return -1;
        }
        /* Firmware supplies its own token/timestamp in responses. Correlate
         * by interface, subtype and command ID, as the firmware's V2 interface does. */
        if (hdr->interface == channel && msg->category == AFKV2_RESPONSE && msg->type == type) {
            ret = afkv2_copy_response(epic, payload, size, packet.cmd.id, rxbuf, rxsize);
            afk_epic_rx_ack(epic);
            return ret;
        }
        printf("AFKV2: received interface %u category %u type %#x while awaiting response\n",
               hdr->interface, msg->category, msg->type);
        if (msg->category == AFKV2_COMMAND &&
            afkv2_handle_command(epic, hdr, msg, payload, size) < 0) {
            afk_epic_rx_ack(epic);
            return -1;
        }
        afk_epic_rx_ack(epic);
    }
    printf("AFKV2: timed out waiting for command %#x response\n", type);
    return -1;
}

int afk_epic_command(afk_epic_ep_t *epic, int channel, u16 sub_type, void *txbuf, size_t txsize,
                     void *rxbuf, size_t *rxsize)
{
    if (epic->afkv2)
        return afkv2_command(epic, channel, sub_type, txbuf, txsize, rxbuf, rxsize);

    struct {
        struct epic_hdr hdr;
        struct epic_sub_hdr sub;
        struct epic_cmd cmd;
    } PACKED msg;

    assert(txsize <= epic->txbuf.sz);
    assert(!rxsize || *rxsize <= epic->rxbuf.sz);

    memset(&msg, 0, sizeof(msg));

    msg.hdr.version = 2;
    msg.hdr.seq = epic->seq++;
    msg.sub.length = sizeof(msg.cmd);
    msg.sub.version = 4;
    msg.sub.category = CAT_COMMAND;
    msg.sub.type = sub_type;
    msg.sub.seq = 0;
    msg.cmd.txbuf = epic->txbuf.dva;
    msg.cmd.txlen = txsize;
    msg.cmd.rxbuf = epic->rxbuf.dva;
    msg.cmd.rxlen = rxsize ? *rxsize : 0;

    memcpy(epic->txbuf.bfr, txbuf, txsize);

    int ret = afk_epic_tx(epic, channel, TYPE_COMMAND, &msg, sizeof msg);
    if (ret < 0) {
        printf("EPIC: failed to transmit command\n");
        return ret;
    }

    struct afk_qe *rmsg;
    struct epic_cmd *rcmd;

    while (true) {
        ret = afk_epic_work(epic->afk, epic->ep);
        if (ret < 0)
            return ret;
        else if (ret != EPIC_DATA_READY)
            continue;
        // will not block
        ret = afk_epic_rx(epic, &rmsg);
        if (ret < 0)
            return ret;

        if (rmsg->type != TYPE_REPLY && rmsg->type != TYPE_NOTIFY) {
            printf("EPIC: got unexpected message type %d during command\n", rmsg->type);
            afk_epic_rx_ack(epic);
            continue;
        }

        u32 rmsg_size = rmsg->size;
        if (rmsg_size < sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr)) {
            printf("EPIC: short message (%u bytes) during command\n", rmsg_size);
            afk_epic_rx_ack(epic);
            return -1;
        }

        struct epic_hdr *hdr = (void *)(rmsg + 1);
        struct epic_sub_hdr *sub = (void *)(hdr + 1);

        if (sub->category == CAT_NOTIFY && sub->type == SUBTYPE_STD_SERVICE) {
            void *payload = rmsg->data + sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr);
            size_t payload_size = rmsg_size - sizeof(struct epic_hdr) - sizeof(struct epic_sub_hdr);
            afk_epic_handle_std_service(epic, rmsg->channel, sub->category, sub->seq, payload,
                                        payload_size);
            afk_epic_rx_ack(epic);
            continue;
        } else if (sub->category != CAT_REPLY || sub->type != sub_type) {
            printf("EPIC: got unexpected message %02x:%04x during command\n", sub->category,
                   sub->type);
            afk_epic_rx_ack(epic);
            continue;
        }

        if (rmsg_size <
            sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr) + sizeof(struct epic_cmd)) {
            printf("EPIC: short reply (%u bytes) during command\n", rmsg_size);
            afk_epic_rx_ack(epic);
            return -1;
        }

        rcmd = (void *)(sub + 1);
        break;
    }

    /* The IOP may reuse the entry once it is acked */
    u32 retcode = rcmd->retcode;
    if (retcode != 0) {
        printf("EPIC: IOP returned 0x%x\n", retcode);
        afk_epic_rx_ack(epic);
        return retcode; // should be negative already
    }

    if (rxsize) {
        u32 rxlen = rcmd->rxlen;
        u64 rcmd_rxbuf = rcmd->rxbuf;
        if (rxlen > *rxsize || rxlen > epic->rxbuf.sz || (rxlen && rcmd_rxbuf && !rxbuf)) {
            printf("EPIC: invalid reply rxlen %u (max %zu, buf %zu)\n", rxlen, *rxsize,
                   epic->rxbuf.sz);
            afk_epic_rx_ack(epic);
            return -1;
        }
        *rxsize = rxlen;

        if (*rxsize && rcmd_rxbuf)
            memcpy(rxbuf, epic->rxbuf.bfr, *rxsize);
    }

    afk_epic_rx_ack(epic);

    return 0;
}

static void afk_epic_notify_handler(afk_epic_ep_t *epic)
{
    struct afk_qe *rmsg;
    // will not block
    int ret = afk_epic_rx(epic, &rmsg);
    if (ret < 0)
        return;

    /* AFKEPV2 callbacks have their own command headers. Never feed these to
     * the legacy EPIC notification parser or its unqualified PHY callbacks. */
    if (epic->afkv2) {
        struct afkv2_hdr *hdr;
        struct afkv2_msg *msg;
        void *payload;
        size_t size;
        if (afkv2_decode(rmsg, &hdr, &msg, &payload, &size)) {
            dprintf("AFKV2: async interface %u category %u type %#x (%zu bytes)\n", hdr->interface,
                    msg->category, msg->type, size);
            if (msg->category == AFKV2_COMMAND &&
                afkv2_handle_command(epic, hdr, msg, payload, size) < 0)
                printf("AFKV2: failed to handle callback\n");
        } else
            printf("AFKV2: malformed async message\n");
        afk_epic_rx_ack(epic);
        return;
    }

    if (rmsg->type != TYPE_NOTIFY) {
        dprintf("EPIC[0x%02x]: got unexpected message type %d in %s\n", epic->ep, rmsg->type,
                __func__);
        afk_epic_rx_ack(epic);
        return;
    }

    u32 rmsg_size = rmsg->size;
    if (rmsg_size < sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr)) {
        printf("EPIC[0x%02x]: short notify message (%u bytes)\n", epic->ep, rmsg_size);
        afk_epic_rx_ack(epic);
        return;
    }

    struct epic_hdr *hdr = (void *)(rmsg + 1);
    struct epic_sub_hdr *sub = (void *)(hdr + 1);

    if (sub->category == CAT_NOTIFY && sub->type == SUBTYPE_STD_SERVICE) {
        void *payload = rmsg->data + sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr);
        size_t payload_size = rmsg_size - sizeof(struct epic_hdr) - sizeof(struct epic_sub_hdr);
        afk_epic_handle_std_service(epic, rmsg->channel, sub->category, sub->seq, payload,
                                    payload_size);
    } else {
        dprintf("EPIC[0x%02x]: %s: rx: Ch %u, Type:0x%02x sub cat:%x type:%x \n", epic->ep,
                __func__, rmsg->channel, rmsg->type, sub->category, sub->type);
    }

    afk_epic_rx_ack(epic);
}

afk_epic_ep_t *afk_epic_start_ep(afk_epic_t *afk, int endpoint, const afk_epic_service_ops_t *ops,
                                 bool notify)
{
    if (!afk || endpoint < 0x20 || endpoint >= 0x30 || afk->endpoint[endpoint - 0x20])
        return NULL;

    afk_epic_ep_t *epic = calloc(1, sizeof(afk_epic_ep_t));
    if (!epic)
        return NULL;

    epic->ep = endpoint;
    epic->afk = afk;
    epic->ops = ops;
    afk->endpoint[endpoint - 0x20] = epic;

    if (notify)
        epic->recv_handler = afk_epic_notify_handler;

    if (!rtkit_start_ep(epic->afk->rtk, endpoint)) {
        printf("EPIC: failed to start endpoint %d\n", endpoint);
        goto err;
    }

    struct rtkit_message msg = {endpoint, FIELD_PREP(RBEP_TYPE, RBEP_INIT)};
    if (!rtkit_send(epic->afk->rtk, &msg)) {
        printf("EPIC: failed to send init message\n");
        goto err;
    }

    while (!epic->started) {
        int ret = afk_epic_poll(epic->afk, endpoint, true);
        if (ret < 0)
            goto err;
        else if (ret > 0)
            printf("EPIC: received unexpected message during init\n");
    }

    return epic;

err:
    /* If RBEP_GETBUF_ACK already handed epic->buf's DVA to the IOP, keep it
     * mapped until a confirmed shutdown rather than unmapping under live DMA. */
    afk->endpoint[endpoint - 0x20] = NULL;
    free(epic);
    return NULL;
}

int afk_epic_shutdown_ep(afk_epic_ep_t *epic)
{
    struct rtkit_message msg = {epic->ep, FIELD_PREP(RBEP_TYPE, RBEP_SHUTDOWN)};
    if (!rtkit_send(epic->afk->rtk, &msg)) {
        printf("EPIC: failed to send shutdown message\n");
        return -1;
    }

    while (epic->started) {
        int ret = afk_epic_poll(epic->afk, epic->ep, true);
        if (ret < 0) {
            /* A timeout does not show that the firmware stopped using the
             * rings: keep them, and the endpoint, for the caller to refuse. */
            printf("EPIC: endpoint 0x%x did not stop; keeping its buffers\n", epic->ep);
            return -1;
        }
    }

    rtkit_free_buffer(epic->afk->rtk, &epic->buf);
    rtkit_free_buffer(epic->afk->rtk, &epic->rxbuf);
    rtkit_free_buffer(epic->afk->rtk, &epic->txbuf);

    epic->afk->endpoint[epic->ep - 0x20] = NULL;

    free(epic);
    return 0;
}

/* The endpoints whose sessions run, as bits from endpoint 0x20. */
u32 afk_epic_live_endpoints(const afk_epic_t *afk)
{
    u32 mask = 0;

    for (int i = 0; afk && i < 0x10; i++)
        if (afk->endpoint[i] && afk->endpoint[i]->started)
            mask |= BIT(i);

    return mask;
}

static const afk_epic_service_ops_t *afk_match_service(afk_epic_ep_t *ep, const char *name)
{
    const afk_epic_service_ops_t *ops;

    if (!name[0])
        return NULL;
    if (!ep->ops)
        return NULL;

    for (ops = ep->ops; ops->name[0]; ops++) {
        if (strcmp(ops->name, name))
            continue;

        return ops;
    }

    return NULL;
}

/* A service an endpoint's firmware announced. */
struct afk_announce {
    u32 channel;
    bool v2;
    const char *service_name; /* in the queue entry, or epic_class */
    char *epic_name;
    char *epic_class;
    s64 unit;
};

static void afk_announce_free(struct afk_announce *an)
{
    free(an->epic_name);
    free(an->epic_class);
    an->epic_name = an->epic_class = NULL;
}

/*
 * Whether @msg, at the head of @epic's RX ring, announces a service: 1 with @an filled in, to be
 * freed with afk_announce_free() before the entry is acknowledged; 0 for any other message.
 */
static int afk_epic_decode_announce(afk_epic_ep_t *epic, struct afk_qe *msg,
                                    struct afk_announce *an)
{
    struct epic_announce *announce;
    size_t props_size;

    memset(an, 0, sizeof(*an));
    an->unit = -1;
    an->channel = msg->channel;

    if (msg->type != TYPE_NOTIFY && msg->type != TYPE_REPLY) {
        dprintf("AFK[ep:%02x]: got unexpected message type %d during iface start\n", epic->ep,
                msg->type);
        return 0;
    }

    struct afkv2_hdr *v2hdr;
    struct afkv2_msg *v2msg;
    void *payload;
    size_t payload_size;
    an->v2 = afkv2_decode(msg, &v2hdr, &v2msg, &payload, &payload_size);
    if (an->v2) {
        if (!v2hdr->interface || v2msg->category != AFKV2_REPORT || v2msg->type != AFKV2_PUBLISH ||
            payload_size < sizeof(*announce))
            return 0;
        announce = payload;
        an->channel = v2hdr->interface;
        props_size = payload_size - sizeof(*announce);
    } else {
        if (epic->afkv2 ||
            msg->size < sizeof(struct epic_hdr) + sizeof(struct epic_sub_hdr) + sizeof(*announce))
            return 0;
        struct epic_hdr *hdr = (void *)msg->data;
        struct epic_sub_hdr *sub = (void *)(hdr + 1);
        if (hdr->version != 2 || sub->category != CAT_REPORT || sub->type != SUBTYPE_ANNOUNCE ||
            sub->length < sizeof(*announce) ||
            sub->length > msg->size - sizeof(*hdr) - sizeof(*sub))
            return 0;
        announce = (void *)(sub + 1);
        props_size = sub->length - sizeof(*announce);
    }

    if (strnlen(announce->name, sizeof(announce->name)) == sizeof(announce->name))
        return 0;

    /* AFKEPV2's disp0 service has only its direct name. DPTX services
     * still publish EPICName/EPICProviderClass/EPICUnit properties. */
    an->service_name = announce->name;
    if (props_size > 36) {
        struct dcp_parse_ctx ctx;

        int ret = parse(announce->props, props_size, &ctx);
        if (ret) {
            printf("AFK[ep:%02x]: bad init props (%zu) for %s\n", epic->ep, props_size,
                   announce->name);
            return 0;
        }
        ret = parse_epic_service_init(&ctx, &an->epic_name, &an->epic_class, &an->unit);
        if (ret && !an->v2) {
            printf("AFK[ep:%02x]: init props err (%zu): %d\n", epic->ep, props_size, ret);
            hexdump(announce->props, props_size);
            afk_announce_free(an);
            return 0;
        }
        if (!ret)
            an->service_name = an->epic_class;
        else
            an->unit = -1;
    }

    return 1;
}

/* Hand @epic's asynchronous messages to the notification handler from now on. */
void afk_epic_set_notify(afk_epic_ep_t *epic)
{
    epic->recv_handler = afk_epic_notify_handler;
}

/*
 * Of @n endpoints started for one interface, with no notification handler, the one whose
 * firmware first announces a service it has ops for: its index, or -1. Firmware can advertise
 * several endpoints where an interface may be and serve it on one: the others stay silent or
 * announce something else. Announcements and other messages before the match are dropped; the
 * matching announcement stays queued for afk_epic_start_interface(). Waits as long as that
 * does for its first announcement, and says so while it waits.
 */
static void afk_wait_report_print(u32 seconds, afk_epic_ep_t *const *eps, int n)
{
    printf("EPIC: still waiting after %us for a service announcement on endpoint", seconds);
    for (int i = 0; i < n; i++)
        printf(" 0x%02x", eps[i]->ep);
    printf("\n");
}

int afk_epic_select_interface(afk_epic_ep_t *const *eps, int n)
{
    afk_epic_t *afk = eps[0]->afk;
    u32 timeout_usec = rtkit_get_timeout(afk->rtk);
    u64 timeout = timeout_usec ? timeout_calculate(timeout_usec) : 0;
    struct afk_wait_report report;
    u32 seconds;

    afk_wait_report_start(&report);
    while (1) {
        for (int i = 0; i < n; i++) {
            afk_epic_ep_t *epic = eps[i];
            struct afk_rb *rb = &epic->rx;
            struct afk_qe *msg;
            struct afk_announce an;

            dma_rmb();
            if (!rb->ready || *rb->rptr == *rb->wptr)
                continue;
            if (afk_epic_rx(epic, &msg) < 0)
                return -1;
            bool announced = afk_epic_decode_announce(epic, msg, &an);
            bool match = announced && afk_match_service(epic, an.service_name);
            if (announced && !match)
                printf("AFK[ep:%02x]: announces %s, not a service it was started for\n", epic->ep,
                       an.service_name);
            afk_announce_free(&an);
            if (match)
                return i;
            afk_epic_rx_ack(epic);
        }

        if (timeout && timeout_expired(timeout)) {
            printf("EPIC: service announce timeout\n");
            return -1;
        }
        if (!timeout && afk_wait_report_due(&report, &seconds))
            afk_wait_report_print(seconds, eps, n);

        /* Endpoint 0 is none of them: a ring message for one leaves its entries queued. */
        int ret = afk_epic_poll(afk, 0, false);
        if (ret < 0)
            return ret;
    }
}

int afk_epic_start_interface(afk_epic_ep_t *epic, void *intf, int expected, size_t txsize,
                             size_t rxsize)
{
    int services = 0;
    struct afk_qe *msg;
    struct afk_wait_report report;
    u32 seconds;

    /* consume messages for other endpoints, syslog or ioreport might be noisy
     * at startup */
    u32 timeout_usec = rtkit_get_timeout(epic->afk->rtk);
    u64 first_timeout = timeout_usec ? timeout_calculate(timeout_usec) : 0;
    afk_wait_report_start(&report);
    while (1) {
        int ret = afk_epic_work(epic->afk, epic->ep);
        if (ret < 0)
            return ret;
        if (ret == EPIC_DATA_READY)
            break;
        if (first_timeout && timeout_expired(first_timeout)) {
            printf("EPIC: service announce timeout\n");
            return -1;
        }
        if (!first_timeout && afk_wait_report_due(&report, &seconds))
            afk_wait_report_print(seconds, &epic, 1);
    }

    u64 timeout = timeout_calculate(500000);

    while (!timeout_expired(timeout)) {
        struct afk_announce an;

        int ret = afk_epic_work(epic->afk, epic->ep);
        if (ret < 0)
            return ret;
        else if (ret != EPIC_DATA_READY)
            continue;

        ret = afk_epic_rx(epic, &msg);
        if (ret < 0)
            return ret;

        if (!afk_epic_decode_announce(epic, msg, &an)) {
            afk_epic_rx_ack(epic);
            continue;
        }

        if (epic->num_channels >= AFK_MAX_CHANNEL) {
            printf("AFK[ep:%02x]: Out of free service for service on channel %d\n", epic->ep,
                   an.channel);
            afk_announce_free(&an);
            afk_epic_rx_ack(epic);
            continue;
        }

        const afk_epic_service_ops_t *ops = afk_match_service(epic, an.service_name);
        if (!ops) {
            printf("AFK[ep:%02x]: unable to match service %s on channel %d\n", epic->ep,
                   an.service_name, an.channel);
            afk_announce_free(&an);
            afk_epic_rx_ack(epic);
            continue;
        }

        afk_epic_service_t *service = &epic->services[epic->num_channels++];
        service->enabled = true;
        service->ops = ops;
        service->intf = intf;
        service->epic = epic;
        service->channel = an.channel;
        service->seq = 0;

        if (an.v2) {
            epic->afkv2 = true;
            printf("AFKV2: opening service %s on interface %u\n", an.service_name, an.channel);
            if (afkv2_open(epic, an.channel) < 0) {
                afk_announce_free(&an);
                afk_epic_rx_ack(epic);
                return -1;
            }
        }

        ops->init(service, an.epic_name, an.service_name, an.unit);
        dprintf("AFK[ep:%02x]: new service %s on channel %d\n", epic->ep, an.service_name,
                an.channel);
        afk_announce_free(&an);

        afk_epic_rx_ack(epic);
        if (++services >= expected)
            break;
    }

    if (!services) {
        printf("AFK[ep:%02x]: too many unexpected messages, giving up\n", epic->ep);
        return -1;
    }

    if (!rtkit_alloc_buffer(epic->afk->rtk, &epic->rxbuf, rxsize)) {
        printf("AFK[ep:%02x]: failed to allocate rx buffer\n", epic->ep);
        return -1;
    }

    if (!rtkit_alloc_buffer(epic->afk->rtk, &epic->txbuf, txsize)) {
        printf("AFK[ep:%02x]: failed to allocate tx buffer\n", epic->ep);
        return -1;
    }

    dprintf("AFK[ep:%02x]: started interface with %d services\n", epic->ep, services);

    return 0;
}

afk_epic_t *afk_epic_init(rtkit_dev_t *rtkit)
{
    afk_epic_t *afk = calloc(sizeof(*afk), 1);

    if (!afk)
        return NULL;

    afk->rtk = rtkit;

    return afk;
}

int afk_epic_shutdown(afk_epic_t *afk)
{
    int ret = 0;

    for (int i = 0; i < 0x10; i++)
        if (afk->endpoint[i] && afk_epic_shutdown_ep(afk->endpoint[i]) < 0)
            ret = -1;

    /* An endpoint that did not stop still refers to the context. */
    if (ret < 0)
        return ret;

    free(afk);

    return 0;
}
