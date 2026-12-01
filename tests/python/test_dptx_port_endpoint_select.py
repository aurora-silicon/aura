# SPDX-License-Identifier: GPL-2.0-only
"""Which endpoint the dptx-port service is bound on, when the firmware advertises two.

Builds the whole of src/afk.c, and dcp_dptx_init() with its helpers from
src/dcp/dptx_port_ep.c, against a model DCP firmware: an RTKit mailbox that answers AFK ring
setup, START and SHUTDOWN per endpoint, and writes AFKv2 service announcements into the AP's
RX rings. RTKit runs with no timeout, as on a DCP that is not ASCWrap-v8, so every wait in
AFK is as unbounded as on the hardware; the model stops the program if the AP is still
waiting after two minutes of its time.

The cases are the layouts seen on firmware 27: the J775c dcpext0 serves the RemotePort
service on 0x2c and its DCPDPService on 0x2a, which stays silent while the ports start
(macOS's IORegistry on that Mac lists dcpdptx-port-epic under endpoint 0x2c and
dcpav-service-epic/dcpdp-service-epic under 0x2a); a dcpext that serves the ports on 0x2a
and announces nothing on 0x2c; and firmware that advertises only one of them.
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def definition(source, name):
    match = re.search(r"^\w[\w *]*?\b" + name + r"\([^;]*?\)\s*\{", source, re.M | re.S)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end] + "\n"


STUBS = {
    "assert.h": "#include <assert.h>\n",
    "string.h": "#include <string.h>\n",
    "malloc.h": "#include <stdlib.h>\n",
    "memory.h": r'''
static inline void dma_mb(void) { __sync_synchronize(); }
static inline void dma_rmb(void) { __sync_synchronize(); }
static inline void dma_wmb(void) { __sync_synchronize(); }
static inline void dc_cvac_range(void *a, size_t n) {}
static inline void dc_ivac_range(void *a, size_t n) {}
''',
    "types.h": r'''
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/* As aura's types.h: 64-bit values are long */
typedef unsigned long u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
typedef long s64;
typedef int32_t s32;
#define PACKED __attribute__((packed))
''',
    "utils.h": r'''
#pragma once
#include <stdio.h>
#include "types.h"
#define USEC_PER_SEC 1000000L
#define BIT(n) (1UL << (n))
#define SZ_16K (1 << 14)
#define GENMASK(h, l) ((~0UL << (l)) & (~0UL >> (63 - (h))))
#define FIELD_PREP(mask, val) ((((u64)(val)) << __builtin_ctzll(mask)) & (mask))
#define FIELD_GET(mask, reg) ((((u64)(reg)) & (mask)) >> __builtin_ctzll(mask))
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((u64)(a) - 1))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define dprintf(...) do { } while (0)
static inline void hexdump(const void *d, size_t n) {}
u64 timeout_calculate(u32 usec);
bool timeout_expired(u64 timeout);
''',
    "rtkit.h": r'''
#pragma once
#include "types.h"
typedef struct rtkit_dev rtkit_dev_t;
struct rtkit_message { u8 ep; u64 msg; };
struct rtkit_buffer { void *bfr; u64 dva; size_t sz; bool owned; };
u32 rtkit_get_timeout(rtkit_dev_t *rtk);
bool rtkit_start_ep(rtkit_dev_t *rtk, u8 ep);
bool rtkit_can_recv(rtkit_dev_t *rtk);
int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg);
bool rtkit_send(rtkit_dev_t *rtk, const struct rtkit_message *msg);
bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz);
bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr);
bool rtkit_access_remote(rtkit_dev_t *rtk, u64 dva, void *buf, size_t size, bool to_iop);
bool rtkit_has_endpoint(rtkit_dev_t *rtk, u32 ep);
''',
    "dcp/parser.h": r'''
#pragma once
#include "../types.h"
struct dcp_parse_ctx { void *blob; u32 pos, len; };
int parse(void *blob, size_t size, struct dcp_parse_ctx *ctx);
int parse_epic_service_init(struct dcp_parse_ctx *handle, char **name, char **class, s64 *unit);
''',
}

MODEL = r'''
/* ---- model firmware ---- */
#define RING 0x2000      /* each ring: three 0x80 header blocks and 0x1e80 of data */
#define RING_BLOCK 0x80
#define RING_DATA (RING - 3 * RING_BLOCK)
enum { SILENT, PORTS, DPSERVICE };
struct fw_ep {
    u32 ep;
    int serves;          /* what it announces once started */
    u64 announce_at_us;  /* model time of the announcement, from START */
    bool started, ring_started, shut, pending;
    u16 tag;
    u8 *buf;
    u32 rx_wptr, tx_rptr;
    int opens, entries;
};
static struct fw_ep fw[2];
static int nfw;
static u32 epmap[8];
static u64 now_us;
static struct rtkit_message queue[64];
static int qhead, qtail;
struct rtkit_dev { int unused; };
static struct rtkit_dev the_rtkit;
static struct { void *p; u64 dva; size_t sz; bool freed; } bufs[16];
static int nbufs;

u64 timeout_calculate(u32 usec) { return now_us + usec; }
bool timeout_expired(u64 timeout) { return now_us >= timeout; }
u32 rtkit_get_timeout(rtkit_dev_t *rtk) { return 0; }
bool rtkit_has_endpoint(rtkit_dev_t *rtk, u32 ep) { return epmap[ep / 32] & BIT(ep % 32); }
bool rtkit_access_remote(rtkit_dev_t *rtk, u64 dva, void *buf, size_t size, bool to_iop)
{
    return false;
}

static struct fw_ep *fw_find(u32 ep)
{
    for (int i = 0; i < nfw; i++)
        if (fw[i].ep == ep)
            return &fw[i];
    return NULL;
}
static void push(u32 ep, u64 msg)
{
    assert(qtail < (int)ARRAY_SIZE(queue));
    queue[qtail++] = (struct rtkit_message){ep, msg};
}

static int parse_called;
int parse(void *blob, size_t size, struct dcp_parse_ctx *ctx)
{
    parse_called++;
    ctx->blob = blob;
    ctx->len = size;
    return memcmp(blob, "P:", 2) ? -1 : 0;
}
/* The model's properties: "P:" name NUL class NUL unit */
int parse_epic_service_init(struct dcp_parse_ctx *ctx, char **name, char **class, s64 *unit)
{
    char *p = (char *)ctx->blob + 2;
    *name = strdup(p);
    p += strlen(p) + 1;
    *class = strdup(p);
    p += strlen(p) + 1;
    *unit = *p;
    return 0;
}

static void fw_announce(struct fw_ep *f)
{
    static const char *const names[] = {"dcpdptx-port-epic", "dcpdp-service-epic"};
    static const char *const classes[] = {"AppleDCPDPTXRemotePort", "DCPDPService"};
    int kind = f->serves == PORTS ? 0 : 1;
    int units = f->serves == PORTS ? 2 : 1;
    u8 *ring = f->buf + RING; /* the AP's RX ring */
    for (int unit = 0; unit < units; unit++) {
        u8 entry[160] = {0};
        u32 off = 16;
        /* afkv2_hdr: seq, reserved, interface, length */
        entry[off] = unit;
        u16 intf = 2 * unit + 1;
        memcpy(entry + off + 2, &intf, 2);
        off += 8;
        /* afkv2_msg: token, type PUBLISH, category REPORT */
        entry[off + 8] = 0x11;
        off += 16;
        strcpy((char *)entry + off, names[kind]);
        off += 32;
        u32 props = 2 + strlen(names[kind]) + 1 + strlen(classes[kind]) + 1 + 1;
        memcpy(entry + off, "P:", 2);
        strcpy((char *)entry + off + 2, names[kind]);
        strcpy((char *)entry + off + 3 + strlen(names[kind]), classes[kind]);
        entry[off + props - 1] = unit;
        props = props < 40 ? 40 : props;
        off += props;
        u32 size = off - 16, length = size - 8, magic = ' POI', zero = 0;
        memcpy(entry, &magic, 4);
        memcpy(entry + 4, &size, 4);
        memcpy(entry + 8, &zero, 4);
        memcpy(entry + 12, &zero, 4);
        memcpy(entry + 16 + 4, &length, 4);
        memcpy(ring + 3 * RING_BLOCK + f->rx_wptr, entry, off);
        f->rx_wptr = ALIGN_UP(f->rx_wptr + off, RING_BLOCK);
        *(volatile u32 *)(ring + 2 * RING_BLOCK) = f->rx_wptr;
        f->entries++;
    }
    push(f->ep, FIELD_PREP(GENMASK(63, 48), 0x85));
}

/* Model time passes while the AP waits for the mailbox. */
static void fw_idle(void)
{
    now_us += 10000;
    if (now_us > 120 * USEC_PER_SEC) {
        printf("model: AP still waiting after 120 s\n");
        fflush(stdout);
        exit(3);
    }
    for (int i = 0; i < nfw; i++)
        if (fw[i].pending && now_us >= fw[i].announce_at_us) {
            fw[i].pending = false;
            fw_announce(&fw[i]);
        }
}

bool rtkit_can_recv(rtkit_dev_t *rtk)
{
    if (qhead == qtail)
        fw_idle();
    return qhead != qtail;
}
int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg)
{
    if (qhead == qtail)
        fw_idle();
    if (qhead == qtail)
        return 0;
    *msg = queue[qhead++];
    if (qhead == qtail)
        qhead = qtail = 0;
    return 1;
}
bool rtkit_start_ep(rtkit_dev_t *rtk, u8 ep)
{
    struct fw_ep *f = fw_find(ep);
    assert(f && rtkit_has_endpoint(rtk, ep));
    f->started = true;
    return true;
}
bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz)
{
    bfr->bfr = aligned_alloc(0x4000, ALIGN_UP(sz, 0x4000));
    memset(bfr->bfr, 0, sz);
    bfr->sz = sz;
    bfr->dva = 0x10010000000ULL + 0x100000 * nbufs;
    bufs[nbufs].p = bfr->bfr;
    bufs[nbufs].dva = bfr->dva;
    bufs[nbufs++].sz = sz;
    return true;
}
bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr)
{
    for (int i = 0; i < nbufs; i++)
        if (bufs[i].p == bfr->bfr && bfr->bfr)
            bufs[i].freed = true;
    free(bfr->bfr);
    bfr->bfr = NULL;
    return true;
}
bool rtkit_send(rtkit_dev_t *rtk, const struct rtkit_message *msg)
{
    struct fw_ep *f = fw_find(msg->ep);
    assert(f && f->started);
    u32 type = FIELD_GET(GENMASK(63, 48), msg->msg);
    switch (type) {
        case 0x80: /* INIT: ask for a buffer for both rings */
            f->tag = 0x40 + f->ep;
            push(f->ep, FIELD_PREP(GENMASK(63, 48), 0x89) |
                            FIELD_PREP(GENMASK(31, 16), (2 * RING) >> 6) | f->tag);
            break;
        case 0xa1: { /* GETBUF_ACK */
            u64 dva = FIELD_GET(GENMASK(47, 0), msg->msg);
            for (int i = 0; i < nbufs; i++)
                if (bufs[i].dva == dva)
                    f->buf = bufs[i].p;
            assert(f->buf);
            for (int r = 0; r < 2; r++)
                *(u32 *)(f->buf + r * RING) = RING_DATA;
            push(f->ep, FIELD_PREP(GENMASK(63, 48), 0x8a) | FIELD_PREP(GENMASK(47, 32), 0) |
                            FIELD_PREP(GENMASK(31, 16), RING >> 6) | f->tag);
            push(f->ep, FIELD_PREP(GENMASK(63, 48), 0x8b) |
                            FIELD_PREP(GENMASK(47, 32), RING >> 6) |
                            FIELD_PREP(GENMASK(31, 16), RING >> 6) | f->tag);
            break;
        }
        case 0xa3: /* START */
            f->ring_started = true;
            push(f->ep, FIELD_PREP(GENMASK(63, 48), 0x86));
            if (f->serves != SILENT) {
                f->pending = true;
                f->announce_at_us += now_us;
            }
            break;
        case 0xa2: { /* the AP's TX: count AFKv2 OPENs */
            u8 *ring = f->buf;
            u32 wptr = FIELD_GET(GENMASK(31, 0), msg->msg);
            while (f->tx_rptr != wptr) {
                u8 *e = ring + 3 * RING_BLOCK + f->tx_rptr;
                u32 size;
                memcpy(&size, e + 4, 4);
                if (e[16 + 8 + 8] == 0x12)
                    f->opens++;
                f->tx_rptr = ALIGN_UP(f->tx_rptr + 16 + size, RING_BLOCK) % RING_DATA;
            }
            break;
        }
        case 0xc0: /* SHUTDOWN */
            f->shut = true;
            f->ring_started = false;
            push(f->ep, FIELD_PREP(GENMASK(63, 48), 0xc1));
            break;
        default:
            printf("model: unexpected message %#lx to endpoint %#x\n", (unsigned long)msg->msg,
                   f->ep);
            exit(2);
    }
    return true;
}
'''

DCP = r'''
/* ---- dptx_port_ep.c's endpoint choice, against the real AFK ---- */
#define DCP_DPTX_PORT_ENDPOINT 0x2a
#define DCP_DPTX_PORT_ENDPOINT_V27 0x2c
#define TXBUF_LEN 0x4000
#define RXBUF_LEN 0x4000
typedef struct dcp_dev { rtkit_dev_t *rtkit; afk_epic_t *afk; } dcp_dev_t;
typedef struct dcp_dptx_if {
    afk_epic_ep_t *epic;
    dcp_dev_t *dcp;
    bool v27;
    int units;
} dcp_dptx_if_t;
static void port_init(afk_epic_service_t *service, const char *name, const char *eclass, s64 unit)
{
    assert(!strcmp(name, "dcpdptx-port-epic") && !strcmp(eclass, "AppleDCPDPTXRemotePort"));
    ((dcp_dptx_if_t *)service->intf)->units++;
}
static const afk_epic_service_ops_t dcp_dptx_ops[] = {
    {.name = "AppleDCPDPTXRemotePort", .init = port_init},
    {},
};
'''

MAIN = r'''
int main(int argc, char **argv)
{
    int scenario = atoi(argv[1]);
    /* 0: the J775c dcpext0: ports on 0x2c after 2.5 s, 0x2a silent.
     * 1: ports on 0x2c, 0x2a announces its DCPDPService first.
     * 2: ports on 0x2a, 0x2c silent.
     * 3: only 0x2c advertised. 4: only 0x2a advertised. */
    static const struct { u32 ep; int serves; u64 at; } layouts[][2] = {
        {{0x2a, SILENT, 0}, {0x2c, PORTS, 2500000}},
        {{0x2a, DPSERVICE, 0}, {0x2c, PORTS, 300000}},
        {{0x2a, PORTS, 0}, {0x2c, SILENT, 0}},
        {{0x2c, PORTS, 0}},
        {{0x2a, PORTS, 0}},
    };
    nfw = scenario >= 3 ? 1 : 2;
    for (int i = 0; i < nfw; i++) {
        fw[i].ep = layouts[scenario][i].ep;
        fw[i].serves = layouts[scenario][i].serves;
        fw[i].announce_at_us = layouts[scenario][i].at;
        epmap[fw[i].ep / 32] |= BIT(fw[i].ep % 32);
    }

    dcp_dev_t dcp = {.rtkit = &the_rtkit};
    dcp.afk = afk_epic_init(&the_rtkit);
    assert(dcp.afk);
    dcp_dptx_if_t *dptx = dcp_dptx_init(&dcp, 2);
    assert(dptx && dptx->units == 2);

    struct fw_ep *bound = fw_find(dptx->epic->ep);
    assert(bound && bound->serves == PORTS && bound->ring_started && !bound->shut);
    assert(bound->opens == 2);
    assert(dptx->v27 == (bound->ep == 0x2c));
    /* Every other endpoint that was started is stopped again, and AFK keeps only the bound one. */
    for (int i = 0; i < nfw; i++)
        if (&fw[i] != bound)
            assert(fw[i].started && fw[i].shut && !fw[i].ring_started);
    assert(afk_epic_live_endpoints(dcp.afk) == BIT(bound->ep - 0x20));
    /* Asynchronous messages on the bound endpoint now reach the notification handler. */
    assert(dptx->epic->recv_handler == afk_epic_notify_handler);
    int frees = 0;
    for (int i = 0; i < nbufs; i++)
        frees += bufs[i].freed;
    assert(frees == nfw - 1);
    printf("bound %#x\n", bound->ep);
    assert(dcp_dptx_shutdown(dptx) == 0);
    assert(afk_epic_shutdown(dcp.afk) == 0);
    return 0;
}
'''


def build(tmp_path):
    for name, text in STUBS.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    (tmp_path / "afk.h").write_text((ROOT / "src/afk.h").read_text())
    dptx = (ROOT / "src/dcp/dptx_port_ep.c").read_text()
    max_eps = re.search(r"^#define DCP_DPTX_MAX_ENDPOINTS .*$", dptx, re.M).group(0)
    program = (ROOT / "src/afk.c").read_text() + MODEL + DCP + max_eps + "\n" + "".join(
        definition(dptx, name)
        for name in ("dcp_dptx_endpoints", "dcp_dptx_stop", "dcp_dptx_init", "dcp_dptx_shutdown")) + MAIN
    src = tmp_path / "select.c"
    src.write_text(program)
    exe = tmp_path / "select"
    subprocess.run([*host_cc(), "-std=gnu11", "-g", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-Wall", "-Werror", "-Wno-unused-function",
                    "-Wno-multichar", "-Wno-address-of-packed-member", str(src), "-o", str(exe)],
                   check=True)
    return exe


def run(exe, scenario):
    out = subprocess.run([str(exe), str(scenario)], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout + out.stderr
    return out.stdout.splitlines()


def test_ports_on_0x2c_with_0x2a_silent(tmp_path):
    """The J775c dcpext0's layout: the AP must not wait on 0x2a, and says it is waiting."""
    lines = run(build(tmp_path), 0)
    assert lines[0] == "dcp-dptx: firmware advertises endpoints 0x2a and 0x2c; starting both"
    waits = [line for line in lines if line.startswith("EPIC: still waiting")]
    assert waits == [
        "EPIC: still waiting after 1s for a service announcement on endpoint 0x2a 0x2c"], lines
    assert "dcp-dptx: endpoint 0x2c announces the dptx-port service" in lines
    assert "dcp-dptx: dptx-port on endpoint 0x2c (v27 layout)" in lines
    opens = [line for line in lines if line.startswith("AFKV2: opening")]
    assert opens == ["AFKV2: opening service AppleDCPDPTXRemotePort on interface 1",
                     "AFKV2: opening service AppleDCPDPTXRemotePort on interface 3"]
    assert lines[-1] == "bound 0x2c"


def test_other_services_announced_first_are_dropped(tmp_path):
    lines = run(build(tmp_path), 1)
    assert "AFK[ep:2a]: announces DCPDPService, not a service it was started for" in lines
    assert lines[-1] == "bound 0x2c"


def test_ports_on_0x2a_with_0x2c_silent(tmp_path):
    lines = run(build(tmp_path), 2)
    assert "dcp-dptx: endpoint 0x2a announces the dptx-port service" in lines
    assert not any("v27 layout" in line for line in lines)
    assert lines[-1] == "bound 0x2a"


def test_one_endpoint_advertised(tmp_path):
    exe = build(tmp_path)
    only_v27 = run(exe, 3)
    assert "dcp-dptx: dptx-port on endpoint 0x2c (v27 layout)" in only_v27
    assert not any("starting both" in line for line in only_v27)
    assert only_v27[-1] == "bound 0x2c"
    only_2a = run(exe, 4)
    assert not any("starting both" in line or "v27" in line for line in only_2a)
    assert only_2a[-1] == "bound 0x2a"
