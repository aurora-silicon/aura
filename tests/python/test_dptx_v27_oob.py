# SPDX-License-Identifier: GPL-2.0-only
"""The firmware-27 dptx-port interface and AFKv2 out-of-band service calls.

Each part is built from the real source against small stand-ins:

 - rtkit.c's rtkit_has_endpoint() and rtkit_access_remote() over a model DART (a table of
   16 KiB pages) and RAM, which is host memory;
 - afk.c's AFKv2 peer-command handling (afkv2_handle_command() and the out-of-band and reject
   paths it uses): the firmware's own service call names its request and reply buffers, which
   are in its DART;
 - dptx_port_ep.c's candidate endpoints and the v27 calls whose layout differs (which candidate
   is bound: test_dptx_port_endpoint_select.py).
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def block(text, start):
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


def function(path, signature):
    text = (ROOT / path).read_text()
    match = re.search(r"^" + re.escape(signature), text, re.M)
    assert match, signature
    return block(text, match.start()) + ";\n" if signature.startswith("struct") else \
        block(text, match.start()) + "\n"


PRELUDE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
typedef int32_t s32;
#define PACKED __attribute__((packed))
#define BIT(n) (1UL << (n))
#define SZ_16K (1 << 14)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define dprintf(...) do { } while (0)
static void dma_rmb(void) {}
static void dma_wmb(void) {}
static int flushed, invalidated;
static u64 last_flush_addr, last_inv_addr;
static size_t last_flush_len, last_inv_len;
static void dc_cvac_range(void *a, size_t n)
{
    assert(((u64)a & 63) == 0 && (n & 63) == 0 && n > 0);
    last_flush_addr = (u64)a;
    last_flush_len = n;
    flushed++;
}
static void dc_civac_range(void *a, size_t n)
{
    assert(((u64)a & 63) == 0 && (n & 63) == 0 && n > 0);
    last_inv_addr = (u64)a;
    last_inv_len = n;
    invalidated++;
}
'''


def run(tmp_path, name, program):
    src = tmp_path / f"{name}.c"
    src.write_text(program)
    exe = tmp_path / name
    subprocess.run([*host_cc(), "-std=gnu11", "-g", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-Wall", "-Werror", "-Wno-unused-function",
                    "-Wno-address-of-packed-member", str(src), "-o", str(exe)], check=True)
    return subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout


RTKIT = r'''
/* RAM is this buffer; the IOP's DART maps 16 KiB pages of it, at DVA (page + 0x100) * 16K */
static u8 ram[8 * SZ_16K] __attribute__((aligned(SZ_16K)));
static u64 ram_base, mem_size_actual;
typedef struct { u64 map[16]; } dart_dev_t; /* DVA page -> physical address, 0 unmapped */
static void *dart_translate_silent(dart_dev_t *d, u64 dva)
{
    u64 page = dva / SZ_16K - 0x100;
    if (page >= 16 || !d->map[page])
        return NULL;
    return (void *)(d->map[page] + (dva & (SZ_16K - 1)));
}
typedef struct { dart_dev_t *dart; u64 dva_base; u32 epmap[8]; bool have_epmap; } rtkit_dev_t;
#define DVA(page, off) (((u64)(page) + 0x100) * SZ_16K + (off))
'''

RTKIT_MAIN = r'''
int main(void)
{
    dart_dev_t dart = {0};
    rtkit_dev_t rtk = {.dart = &dart, .dva_base = 0x10000000000ULL, .have_epmap = true};
    ram_base = (u64)ram;
    mem_size_actual = sizeof(ram);
    dart.map[0] = (u64)ram + 3 * SZ_16K; /* two pages, not contiguous in RAM */
    dart.map[1] = (u64)ram + 1 * SZ_16K;
    dart.map[2] = (u64)ram + 100 * SZ_16K; /* outside RAM */

    /* the endpoint map */
    rtk.epmap[1] = BIT(0x2c - 32);
    assert(rtkit_has_endpoint(&rtk, 0x2c) && !rtkit_has_endpoint(&rtk, 0x2a));
    assert(!rtkit_has_endpoint(&rtk, 256));
    rtk.have_epmap = false;
    assert(!rtkit_has_endpoint(&rtk, 0x2c));

    /* a span across two pages, with the IOP's DRAM-mask bit set as it addresses them */
    u8 out[64], in[64];
    for (int i = 0; i < 64; i++)
        out[i] = i + 1;
    u64 dva = rtk.dva_base | DVA(0, SZ_16K - 32);
    assert(rtkit_access_remote(&rtk, dva, out, sizeof(out), true));
    assert(!memcmp(ram + 4 * SZ_16K - 32, out, 32) && !memcmp(ram + SZ_16K, out + 32, 32));
    assert(flushed == 2);
    assert(rtkit_access_remote(&rtk, dva, in, sizeof(in), false) && !memcmp(in, out, 64));
    assert(invalidated == 2);
    /* an unaligned span crossing a 64-byte boundary covers both cache lines */
    u8 unaligned_out[24], unaligned_in[24];
    for (int i = 0; i < 24; i++)
        unaligned_out[i] = 0xa0 + i;
    assert(rtkit_access_remote(&rtk, DVA(0, 0x30), unaligned_out, sizeof(unaligned_out), true));
    assert(last_flush_addr == dart.map[0] && last_flush_len == 128);
    assert(rtkit_access_remote(&rtk, DVA(0, 0x30), unaligned_in, sizeof(unaligned_in), false));
    assert(last_inv_addr == dart.map[0] && last_inv_len == 128);
    assert(!memcmp(unaligned_in, unaligned_out, sizeof(unaligned_out)));
    /* the check alone */
    assert(rtkit_access_remote(&rtk, dva, NULL, 64, true));

    /* a page that is not mapped, or not RAM: nothing is copied, not even the part that is */
    memset(ram, 0, sizeof(ram));
    assert(!rtkit_access_remote(&rtk, DVA(1, SZ_16K - 8), out, 16, true));
    assert(!rtkit_access_remote(&rtk, DVA(2, 0), out, 16, true));
    assert(!rtkit_access_remote(&rtk, DVA(5, 0), out, 16, true));
    for (size_t i = 0; i < sizeof(ram); i++)
        assert(!ram[i]);
    /* empty, wrapping, or no DART */
    assert(!rtkit_access_remote(&rtk, DVA(0, 0), out, 0, true));
    assert(!rtkit_access_remote(&rtk, ~0ULL - 4, out, 16, true));
    rtk.dart = NULL;
    assert(!rtkit_access_remote(&rtk, DVA(0, 0), out, 16, true));
    puts("ok");
    return 0;
}
'''


def test_rtkit_remote_access(tmp_path):
    source = PRELUDE + RTKIT
    for sig in ("bool rtkit_has_endpoint(", "static void *rtkit_remote_page(",
                "bool rtkit_access_remote("):
        source += function("src/rtkit.c", sig)
    assert run(tmp_path, "rtkit", source + RTKIT_MAIN).strip() == "ok"


AFK = r'''
typedef struct { int unused; } rtkit_dev_t;
static u8 peer_tx[256], peer_rx[256];
static bool rx_unmapped;
#define PEER_TX 0x10010004000ULL
#define PEER_RX 0x10010008000ULL
static bool rtkit_access_remote(rtkit_dev_t *rtk, u64 dva, void *buf, size_t size, bool to_iop)
{
    u8 *peer = dva == PEER_TX ? peer_tx : dva == PEER_RX && !rx_unmapped ? peer_rx : NULL;
    if (!peer || size > sizeof(peer_tx))
        return false;
    if (buf) {
        if (to_iop)
            memcpy(peer, buf, size);
        else
            memcpy(buf, peer, size);
    }
    return true;
}
struct afk_epic_service;
typedef struct {
    const char *name;
    u32 (*call_v2)(struct afk_epic_service *s, u16 group, u32 command, const void *data,
                   size_t data_size, void *reply, size_t reply_size);
} afk_epic_service_ops_t;
typedef struct afk_epic_service { const afk_epic_service_ops_t *ops; } afk_epic_service_t;
typedef struct { rtkit_dev_t *rtk; } afk_epic_t;
typedef struct { afk_epic_t *afk; u8 seq; } afk_epic_ep_t;
enum { SUBTYPE_STD_SERVICE = 0xc0 };
static afk_epic_service_t service;
static afk_epic_service_t *afk_epic_find_service(afk_epic_ep_t *e, u32 ch)
{
    return ch == 3 ? &service : NULL;
}
static u8 sent[512];
static size_t sent_len;
static int afk_epic_tx(afk_epic_ep_t *e, u16 a, u16 b, void *p, size_t n)
{
    assert(n <= sizeof(sent));
    memcpy(sent, p, n);
    sent_len = n;
    return 0;
}
static u16 got_group;
static u32 got_command, got_len, answer = 0;
static u32 call_v2(afk_epic_service_t *s, u16 group, u32 command, const void *data,
                   size_t data_size, void *reply, size_t reply_size)
{
    got_group = group;
    got_command = command;
    got_len = data_size;
    memset(reply, 0xab, reply_size);
    return answer;
}
'''

AFK_MAIN = r'''
static struct {
    struct afkv2_hdr hdr;
    struct afkv2_msg msg;
    struct afkv2_cmd cmd;
    struct afkv2_oob oob;
} PACKED pkt;

static int deliver(u8 flags, u32 capacity, u32 txlen, u32 rxlen)
{
    pkt.hdr = (struct afkv2_hdr){.interface = 3, .length = sizeof(pkt) - sizeof(pkt.hdr)};
    pkt.msg = (struct afkv2_msg){.token = 0x77, .type = SUBTYPE_STD_SERVICE,
                                 .category = AFKV2_COMMAND};
    pkt.cmd = (struct afkv2_cmd){.flags = flags, .id = 9, .value = capacity};
    pkt.oob = (struct afkv2_oob){.rxbuf = PEER_RX, .txbuf = PEER_TX, .rxlen = rxlen,
                                 .txlen = txlen};
    sent_len = 0;
    got_command = ~0u;
    return afkv2_handle_command(&ep, &pkt.hdr, &pkt.msg, &pkt.cmd,
                                sizeof(pkt.cmd) + sizeof(pkt.oob));
}

static struct afkv2_cmd *reply_cmd(void)
{
    return (void *)(sent + sizeof(struct afkv2_hdr) + sizeof(struct afkv2_msg));
}

static struct afkv2_oob *reply_oob(void)
{
    return (void *)(reply_cmd() + 1);
}

int main(void)
{
    static const afk_epic_service_ops_t ops = {.name = "x", .call_v2 = call_v2};
    service.ops = &ops;
    rtkit_dev_t rtk;
    afk_epic_t afk = {&rtk};
    ep.afk = &afk;

    /* the firmware's request in its buffer: group 0, command 7, 16 bytes of arguments */
    struct afkv2_service_call call = {.group = 0, .command = 7, .length = 16,
                                      .magic = 0x69706378};
    memcpy(peer_tx, &call, sizeof(call));
    memset(peer_tx + sizeof(call), 0x5a, 16);

    assert(!deliver(1, 128, sizeof(call) + 16, 96));
    assert(got_group == 0 && got_command == 7 && got_len == 16);
    struct afkv2_cmd *rc = reply_cmd();
    assert(rc->flags == 1 && rc->id == 9 && rc->value == 0);
    assert(reply_oob()->rxbuf == PEER_RX && reply_oob()->rxlen == 96);
    /* the reply went to the firmware's buffer: its call header, then the answer */
    struct afkv2_service_call *rcall = (void *)peer_rx;
    assert(rcall->magic == 0x69706378 && rcall->command == 7 && rcall->length == 96 - 64);
    assert(peer_rx[64] == 0xab && peer_rx[95] == 0xab);

    /* a failing call: its status in the response, and no reply bytes */
    answer = 0xe00002c2;
    memset(peer_rx, 0, sizeof(peer_rx));
    assert(!deliver(1, 128, sizeof(call) + 16, 96));
    assert(reply_cmd()->value == 0xe00002c2 && reply_oob()->rxlen == 0 && !peer_rx[0]);
    answer = 0;

    /* refused before any call: a reply bigger than the capacity, a reply buffer the DART does
     * not map, a request too short or with a bad magic */
    assert(!deliver(1, 64, sizeof(call) + 16, 96) && got_command == ~0u && sent_len);
    assert(reply_cmd()->value == 0xe00002c7);
    rx_unmapped = true;
    assert(!deliver(1, 128, sizeof(call) + 16, 96) && got_command == ~0u);
    rx_unmapped = false;
    assert(!deliver(1, 128, 8, 96) && got_command == ~0u);
    ((struct afkv2_service_call *)peer_tx)->magic = 0;
    assert(!deliver(1, 128, sizeof(call) + 16, 96) && got_command == ~0u);
    assert(reply_cmd()->value == 0xe00002c7 && reply_oob()->rxlen == 0);
    puts("ok");
    return 0;
}
'''


def test_afkv2_oob_service_call(tmp_path):
    source = PRELUDE + AFK
    for sig in ("struct afkv2_hdr {", "struct afkv2_msg {", "struct afkv2_cmd {",
                "struct afkv2_oob {", "struct afkv2_service_call {"):
        source += function("src/afk.c", sig)
    afk = (ROOT / "src/afk.c").read_text()
    enum = afk[afk.index("enum {\n    AFKV2_REPORT"):]
    source += enum[:enum.index("};") + 2] + "\nstatic afk_epic_ep_t ep;\n"
    source += "#define AFKV2_OOB_MAX SZ_16K\n"
    for sig in ("static int afkv2_reject_command(", "static int afkv2_handle_oob_command(",
                "static int afkv2_handle_command("):
        source += function("src/afk.c", sig)
    out = run(tmp_path, "afk", source + AFK_MAIN)
    assert out.splitlines()[-1] == "ok", out
    assert "group 0 command 7 status 0xe00002c2" in out


DPTX = r'''
typedef struct { u32 epmap[8]; } rtkit_dev_t;
static bool rtkit_has_endpoint(rtkit_dev_t *r, u32 ep) { return r->epmap[ep / 32] & BIT(ep % 32); }
typedef struct { u32 format, voltage, pre_emphasis; } dptx_drive_settings_t;
typedef struct { int unused; } dptx_phy_t;
static int drive_calls;
static int dptx_phy_set_drive_settings(dptx_phy_t *p, const dptx_drive_settings_t *s, u32 n)
{
    drive_calls++;
    return 0;
}
typedef struct { void *cookie; } afk_epic_service_t;
typedef struct {
    dptx_phy_t *phy;
    dptx_drive_settings_t drive[4];
} dptx_port_t;
enum { DPTX_APCALL_SET_DRIVE_SETTINGS = 3, DPTX_APCALL_GET_DRIVE_SETTINGS = 4,
       DPTX_APCALL_SET_TILED_DISPLAY_HINTS = 21 };
'''

DPTX_MAIN = r'''
int main(void)
{
    u32 eps[DCP_DPTX_MAX_ENDPOINTS];
    rtkit_dev_t r = {0};
    /* both advertised: both are candidates, and the announcements decide */
    r.epmap[1] = BIT(0x2a - 32) | BIT(0x2c - 32);
    assert(dcp_dptx_endpoints(&r, eps) == 2 && eps[0] == 0x2a && eps[1] == 0x2c);
    r.epmap[1] = BIT(0x2c - 32);
    assert(dcp_dptx_endpoints(&r, eps) == 1 && eps[0] == 0x2c);
    r.epmap[1] = BIT(0x2a - 32);
    assert(dcp_dptx_endpoints(&r, eps) == 1 && eps[0] == 0x2a);
    /* neither, or no endpoint map: 0x2a, as before */
    r.epmap[1] = 0;
    assert(dcp_dptx_endpoints(&r, eps) == 1 && eps[0] == 0x2a);

    dptx_phy_t phy;
    dptx_port_t port = {.phy = &phy};
    afk_epic_service_t s = {&port};
    u8 data[160], reply[160];

    /* group 1 link records come back as given, result words and the tail cleared */
    memset(data, 0x11, sizeof(data));
    assert(!dptxport_call_v27(&s, 1, 4, data, 80, reply, 80));
    assert(reply[0] == 0x11 && !reply[16] && !reply[19] && reply[20] == 0x11 && !reply[32] &&
           !reply[79]);
    assert(!dptxport_call_v27(&s, 1, 3, data, 80, reply, 80) && !reply[0] && reply[16] == 0x11);
    assert(dptxport_call_v27(&s, 1, 3, data, 2, reply, 2) == 0xe00002c2);
    /* other groups and commands are left to the common handler */
    assert(dptxport_call_v27(&s, 1, 9, data, 80, reply, 80) == 1);
    assert(dptxport_call_v27(&s, 0, 7, data, 32, reply, 32) == 1);

    /* tiling hints: one pipe */
    memset(data, 0x22, sizeof(data));
    assert(!dptxport_call_v27(&s, 0, DPTX_APCALL_SET_TILED_DISPLAY_HINTS, data, 160, reply, 160));
    assert(reply[0] == 0x22 && !reply[0x90] && !reply[0x93] && reply[0x94] == 0x22);
    assert(dptxport_call_v27(&s, 0, DPTX_APCALL_SET_TILED_DISPLAY_HINTS, data, 48, reply, 160) ==
           0xe00002c2);

    /* drive settings: two lanes set, then read back */
    memset(data, 0, sizeof(data));
    u32 two = 2;
    dptx_drive_settings_t lanes[2] = {{0, 1, 2}, {0, 3, 0}};
    memcpy(data + 16, &two, 4);
    memcpy(data + 32, lanes, sizeof(lanes));
    assert(!dptxport_call_v27(&s, 0, DPTX_APCALL_SET_DRIVE_SETTINGS, data, 64, reply, 64));
    assert(drive_calls == 1 && !memcmp(port.drive, lanes, sizeof(lanes)));
    memset(data, 0, sizeof(data));
    memcpy(data, &two, 4);
    assert(!dptxport_call_v27(&s, 0, DPTX_APCALL_GET_DRIVE_SETTINGS, data, 32, reply, 64));
    assert(!memcmp(reply, &two, 4) && !memcmp(reply + 32, lanes, sizeof(lanes)));
    /* levels beyond DisplayPort's are refused without touching the PHY */
    dptx_drive_settings_t bad = {0, 2, 2};
    memset(data, 0, sizeof(data));
    u32 one = 1;
    memcpy(data + 16, &one, 4);
    memcpy(data + 32, &bad, sizeof(bad));
    assert(dptxport_call_v27(&s, 0, DPTX_APCALL_SET_DRIVE_SETTINGS, data, 64, reply, 64) ==
           0xe00002c2 && drive_calls == 1);
    /* more lanes than there are, or a record too short for them */
    u32 five = 5;
    memcpy(data + 16, &five, 4);
    assert(dptxport_call_v27(&s, 0, DPTX_APCALL_SET_DRIVE_SETTINGS, data, 160, reply, 160) ==
           0xe00002c2);
    memcpy(data + 16, &two, 4);
    assert(dptxport_call_v27(&s, 0, DPTX_APCALL_SET_DRIVE_SETTINGS, data, 40, reply, 64) ==
           0xe00002c2);
    /* a SET_DRIVE_SETTINGS reply too short for the lanes is refused without touching the PHY */
    assert(dptxport_call_v27(&s, 0, DPTX_APCALL_SET_DRIVE_SETTINGS, data, 64, reply, 32) ==
           0xe00002c2 && drive_calls == 1);
    puts("ok");
    return 0;
}
'''


def test_dptx_v27(tmp_path):
    source = PRELUDE + DPTX + "#define DCP_DPTX_PORT_ENDPOINT 0x2a\n" \
        "#define DCP_DPTX_PORT_ENDPOINT_V27 0x2c\n#define DCP_DPTX_MAX_ENDPOINTS 2\n"
    for sig in ("static int dcp_dptx_endpoints(", "static u64 dptxport_call_v27("):
        source += function("src/dcp/dptx_port_ep.c", sig)
    out = run(tmp_path, "dptx", source + DPTX_MAIN)
    assert out.splitlines() == ["ok"], out


def test_v27_connection_layout():
    """The connection, display request and hotplug calls take the v27 layout on v27 only."""
    src = (ROOT / "src/dcp/dptx_port_ep.c").read_text()
    for sig in ("int dptxport_validate_connection(", "int dptxport_connect(",
                "int dptxport_request_display(", "int dptxport_set_hpd("):
        body = block(src, src.index(sig))
        assert "dptx_v27(service)" in body, sig
    connect = block(src, src.index("int dcp_dptx_connect("))
    assert connect.index("dptxport_validate_connection") < connect.index("dptxport_connect(")


DISCONNECT = r'''
typedef struct { int unused; } afk_epic_service_t;
typedef struct { struct { afk_epic_service_t *service; } port[2]; } dcp_dptx_if_t;
static char calls[8];
static int hpd_ret;
static int dptxport_set_hpd(afk_epic_service_t *s, bool hpd)
{
    assert(s && !hpd);
    strcat(calls, "h");
    return hpd_ret;
}
static int dptxport_release_display(afk_epic_service_t *s)
{
    assert(s);
    strcat(calls, "r");
    return 0;
}
'''

DISCONNECT_MAIN = r'''
int main(void)
{
    afk_epic_service_t s = {0};
    dcp_dptx_if_t d = {.port = {{&s}, {NULL}}};
    assert(dcp_dptx_disconnect(&d, 0) == 0 && !strcmp(calls, "hr"));
    /* The display is not released with HPD still high. */
    calls[0] = 0;
    hpd_ret = -5;
    assert(dcp_dptx_disconnect(&d, 0) == -5 && !strcmp(calls, "h"));
    /* A port that is not there. */
    assert(dcp_dptx_disconnect(&d, 1) == -1 && dcp_dptx_disconnect(&d, 2) == -1);
    assert(!strcmp(calls, "h"));
    puts("ok");
    return 0;
}
'''


def test_disconnect_lowers_hpd_first(tmp_path):
    source = PRELUDE + DISCONNECT + function("src/dcp/dptx_port_ep.c", "int dcp_dptx_disconnect(")
    out = run(tmp_path, "disconnect", source + DISCONNECT_MAIN)
    assert out.splitlines() == ["ok"], out
