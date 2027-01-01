# SPDX-License-Identifier: MIT
"""The external display coprocessors put to rest before Windows starts
(src/hv/windows/hv_s2r_extoff.h), simulated.

The order first: behind the ops is a firmware that goes away at a chosen step, does not have a
chosen step, and takes its power domains down at a chosen one, and every pair of such firmwares
is run.  Then the platform's part, with a display firmware behind its mailbox that sees memory
only as far as the caches were cleaned, calls the AP back, and takes no idle before every call
is answered.  Its calls, their sizes and the answers it wants are those recorded between Linux's
driver and this Mac's firmware.  The cases follow the header's list of failures.  Nothing here
touches hardware.
"""

from pathlib import Path
import re
import shutil
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

ORDER = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hv_s2r_extoff.h"

#define START HV_S2R_EXTOFF_START
#define SERV  HV_S2R_EXTOFF_SERVICE
#define REL   HV_S2R_EXTOFF_RELEASE
#define IDLE  HV_S2R_EXTOFF_IDLE
#define CYCLE HV_S2R_EXTOFF_CYCLE
#define STEPS HV_S2R_EXTOFF_STEPS

struct fw {
    int runs, gone_at, missing, off_at, off_needs; /* what it is */
    int stopped, gone, taken[STEPS], last, falling; /* where it is */
    uint32_t pipes;
};

static struct fw fw[2];
static int noted, stepped;

static bool running(void *ctx, unsigned int port)
{
    (void)ctx;
    return fw[port].runs;
}

static uint32_t pipes(void *ctx, unsigned int port, uint32_t wait_us)
{
    (void)ctx;
    assert(wait_us <= HV_S2R_EXTOFF_SETTLE_US);
    if (fw[port].falling && wait_us == HV_S2R_EXTOFF_SETTLE_US)
        fw[port].pipes = 0; /* they take a while */
    return fw[port].pipes;
}

static enum hv_s2r_extoff_answer step(void *ctx, unsigned int port, enum hv_s2r_extoff_step s)
{
    struct fw *f = &fw[port];

    (void)ctx;
    assert(s < STEPS && f->runs && !f->gone); /* 1: nothing is sent to a firmware given up */
    assert(noted == stepped++);               /* each answer is said before the next step */
    assert(!f->taken[s]++ && (int)s > f->last);
    assert(s == START || f->taken[START]);
    f->last = s;
    assert(!f->stopped || s == CYCLE);  /* 6 */
    assert(s != CYCLE || (f->stopped && f->pipes)); /* only a stopped port's power is cycled */
    if (f->gone_at == (int)s) {
        f->gone = 1;
        return HV_S2R_EXTOFF_GONE;
    }
    if (f->missing & 1 << s)
        return HV_S2R_EXTOFF_NOT_DONE;
    if (f->off_at == (int)s && (!f->off_needs || f->taken[f->off_needs]))
        f->falling = 1;
    f->stopped |= s == IDLE;
    return HV_S2R_EXTOFF_DONE;
}

static void note(void *ctx, unsigned int port, enum hv_s2r_extoff_step s,
                 enum hv_s2r_extoff_answer a, uint32_t p)
{
    (void)ctx;
    (void)s;
    (void)a;
    assert(p == fw[port].pipes);
    noted++;
}

static const struct hv_s2r_extoff_ops ops = {NULL, running, pipes, step, note};

/* gone at a step or never; steps it lacks; what takes the pipes down, and after which other */
static int kinds(struct fw *out)
{
    static const int off[][2] = {{STEPS, 0}, {START, 0}, {SERV, 0}, {REL, 0}, {IDLE, 0}, {IDLE, SERV}, {CYCLE, 0}};
    static const int missing[] = {0, 1 << START, 1 << SERV | 1 << REL, 1 << REL, 1 << CYCLE};
    int n = 0;

    for (int gone = START; gone <= STEPS; gone++)
        for (int m = 0; m < 5; m++)
            for (unsigned int i = 0; i < sizeof(off) / sizeof(off[0]); i++)
                out[n++] = (struct fw){.runs = 1,
                                       .gone_at = gone,
                                       .missing = missing[m],
                                       .off_at = off[i][0],
                                       .off_needs = off[i][1],
                                       .last = -1,
                                       .pipes = 0x5f};
    out[n++] = (struct fw){.runs = 0, .gone_at = STEPS, .off_at = STEPS, .pipes = 0x5f, .last = -1};
    out[n++] = (struct fw){.runs = 1, .gone_at = STEPS, .off_at = STEPS, .pipes = 0, .last = -1};
    return n;
}

static void check(const struct hv_s2r_extoff_result *r, const bool stop[2])
{
    for (int j = 0; j < 2; j++) {
        const struct fw *f = &fw[j];

        if (!stop[j])
            assert(r->end[j] == HV_S2R_EXTOFF_LEFT && !f->taken[START]);
        assert(!(f->gone && r->end[j] != HV_S2R_EXTOFF_LOST));
        assert((r->off_after[j] < STEPS) == (f->taken[START] && !f->pipes));
        assert(r->off_after[j] == STEPS || (int)r->off_after[j] == f->off_at);
        switch (r->end[j]) {
            case HV_S2R_EXTOFF_LEFT: /* 2: nothing after a start that sent nothing */
                assert(!stop[j] || (f->missing & 1 << START));
                assert(f->last <= START);
                break;
            case HV_S2R_EXTOFF_NOT_RUNNING:
                assert(!f->runs && !f->taken[START]);
                break;
            case HV_S2R_EXTOFF_ALREADY:
                assert(!f->pipes && !f->taken[START]);
                break;
            case HV_S2R_EXTOFF_OFF:
                assert(!f->pipes && f->stopped && !f->gone);
                break;
            case HV_S2R_EXTOFF_STILL_ON: /* 10: only after everything it was to take */
                assert(f->pipes && f->stopped && !f->gone);
                assert(f->taken[SERV] && f->taken[REL] && f->taken[CYCLE]);
                break;
            case HV_S2R_EXTOFF_LOST:
                assert(f->gone);
                break;
        }
    }
}

static void values(void)
{
    static const char *const bad[] = {"", "\n", "1", "1\n", "2", "12", "21", "-1", "111", "1 1", "1a"};
    bool stop[2];

    for (unsigned int i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        stop[0] = stop[1] = true;
        assert(!hv_s2r_extoff_parse(bad[i], stop) && !stop[0] && !stop[1]);
    }
    assert(hv_s2r_extoff_parse("01", stop) && !stop[0] && stop[1]);
    assert(hv_s2r_extoff_parse("10\nwinhib=1", stop) && stop[0] && !stop[1]);
}

int main(void)
{
    static struct fw all[512];
    struct hv_s2r_extoff_result r;
    int n = kinds(all), ends[6] = {0};

    values();
    for (int a = 0; a < n; a++)
        for (int b = 0; b < n; b++)
            for (int s = 0; s < 4; s++) {
                const bool stop[2] = {s & 1, s & 2};

                fw[0] = all[a];
                fw[1] = all[b];
                noted = stepped = 0;
                memset(&r, 0xff, sizeof(r));
                hv_s2r_extoff_run(&r, &ops, stop);
                assert(noted == stepped);
                check(&r, stop);
                ends[r.end[0]]++;
                ends[r.end[1]]++;
            }
    for (int i = 0; i < 6; i++)
        assert(ends[i]);
    puts("ok");
    return 0;
}
"""

STUBS = r"""
#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define PACKED            __attribute__((packed))
#define UNUSED(x)         (void)(x)
#define BIT(x)            (1UL << (x))
#define GENMASK(h, l)     ((~0UL << (l)) & (~0UL >> (63 - (h))))
#define FIELD_GET(m, v)   (((v) & (m)) >> __builtin_ctzl(m))
#define FIELD_PREP(m, v)  (((u64)(v) << __builtin_ctzl(m)) & (m))
#define ARRAY_SIZE(a)     (sizeof(a) / sizeof((a)[0]))
#define min(a, b)         ((size_t)(a) < (size_t)(b) ? (size_t)(a) : (size_t)(b))
#define SZ_16K            0x4000UL
#define SZ_32M            0x2000000UL
#define T8142             0x8142
#define sysop(x)          sim_barrier()
#define ADT_FOREACH_CHILD(adt, node) for (int c_ = 0; c_ < 1; c_++)
#define ADT_GETPROP(adt, node, name, val) sim_prop(node, name, val, sizeof(*(val)))
#define ADT_GETPROP_ARRAY(adt, node, name, arr) sim_prop(node, name, arr, sizeof(arr))
#define ALIGN_UP(x, a)    (((x) + ((a) - 1)) & ~((a) - 1))
typedef struct { int port; } asc_dev_t;
typedef struct { int port; } dart_dev_t;
typedef struct { u64 start, end; } iova_domain_t;
typedef struct { int port; } rtkit_dev_t;
struct asc_message { u64 msg0; u32 msg1; };
struct rtkit_message { u8 ep; u64 msg; };
struct rtkit_buffer { void *bfr; u64 dva; size_t sz; };
enum { V27_0, V27_2, V27_3B };
struct fw_version_info { int version; const char *string; };
extern struct fw_version_info os_firmware;
extern u32 chip_id;
extern void *adt;
void sim_barrier(void);
int sim_prop(int node, const char *name, void *val, size_t size);
int adt_path_offset(void *adt, const char *path);
const void *adt_getprop(void *adt, int node, const char *name, u32 *len);
int adt_path_offset_trace(void *adt, const char *path, int *out);
int adt_get_reg(void *adt, int *path, const char *name, int idx, u64 *base, u64 *size);
bool adt_is_compatible(void *adt, int node, const char *name);
u32 read32(u64 pa);
void write32(u64 pa, u32 val);
void udelay(u32 us);
u64 get_ticks(void);
u64 ticks_to_usecs(u64 t);
u64 timeout_calculate(u32 us);
bool timeout_expired(u64 t);
void dc_cvac_range(void *p, size_t n);
void dc_ivac_range(void *p, size_t n);
asc_dev_t *asc_init(const char *path);
bool asc_recv(asc_dev_t *a, struct asc_message *m);
dart_dev_t *dart_init_adt_display(const char *path, int inst, int sid);
void *dart_translate_silent(dart_dev_t *d, u64 iova);
iova_domain_t *iovad_init(u64 start, u64 end);
bool iova_reserve(iova_domain_t *d, u64 iova, size_t n);
rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *a, dart_dev_t *d, iova_domain_t *i, void *s, bool sram);
bool rtkit_boot_timed(rtkit_dev_t *r, u32 us);
bool rtkit_has_endpoint(rtkit_dev_t *r, u32 ep);
bool rtkit_start_ep(rtkit_dev_t *r, u8 ep);
bool rtkit_alloc_buffer(rtkit_dev_t *r, struct rtkit_buffer *b, size_t n);
bool rtkit_send(rtkit_dev_t *r, const struct rtkit_message *m);
int rtkit_recv(rtkit_dev_t *r, struct rtkit_message *m);
bool rtkit_idle_served(rtkit_dev_t *r);
void iodev_console_flush(void);
"""

PLATFORM = r"""
#include "stubs.h"
#include "hv/windows/hv_s2r_extoff.h"

#define PS      0x380700000ULL
#define VM_BASE 0x10000000000ULL
#define DVA     (VM_BASE + 0x2004000)
#define SHMEM   0x100000

static const u64 asc_pa[2] = {0x506e00044, 0x3aae00044};
static const u32 words[2][4] = {{0x428, 0x418, 0x308, 0x420}, {0x3b8, 0x3a8, 0x2b8, 0x3b0}};
static const u32 pipe_[2][7] = {{0x528, 0x530, 0x538, 0x540, 0x548, 0x550, 0x570},
                                {0x4a8, 0x4b0, 0x4b8, 0x4c0, 0x4c8, 0x4d0, 0x558}};
/* where a call's packet is, by context; 0: the firmware makes none there */
static const u32 area[8] = {0x60000, 0x40000, 0, 0x40000, 0x68000, 0x48000, 0, 0x48000};

/* What the pipes go off after.  Nothing: they stay on. */
enum { NEVER, AT_START, AT_SERVICE, AT_RELEASE, AT_IDLE, AT_IDLE_SERVED, AT_POWER };

/*
 * The service's start as recorded, repeats left out: the firmware's calls ('D') in their order,
 * the AP's (' ' before 'A') where they have to come, and '<' where the firmware answers one.
 */
struct line {
    const char *tag;
    u32 in, out;
    u8 answer[12]; /* the answer's first bytes; zeroes after them */
};
static const struct line start[] = {
    {"D603", 0, 0, {0}},       {"D107", 0, 4, {1}},      {"D108", 0, 4, {1}},
    {"D109", 0, 4, {1}},       {"D110", 0, 4, {1}},      {"D414", 0x50, 4, {1}},
    {"D415", 0x4c, 4, {1}},    {"D413", 0x1048, 4, {1}}, {"D111", 0, 4, {0}},
    {"D112", 0, 4, {1}},       {"D300", 0x10, 0, {0}},   {"D100", 0, 0, {0}},
    {"A391", 0, 4, {0}},       {"<", 0, 0, {0}},         {".", 0, 0, {0}},
    {"D401", 0x50, 12, {0xd5, 0x0b, 0, 0, 0, 0, 0, 0, 1}},
    {"D206", 0, 4, {1}},       {"A136", 0, 4, {0}},      {"<", 0, 0, {0}},
    {".", 0, 0, {0}},          {"D207", 0, 4, {1}},      {"D552", 0x1044, 4, {1}},
    {"D124", 0x64, 0x24, {2}}, {"D561", 0x1044, 4, {1}}, {"D101", 0, 4, {0}},
    {"D565", 0x48, 4, {1}},    {"D102", 0x44, 0, {0}},   {"D000", 0, 4, {1}},
    {"A035", 0, 4, {0}},       {"<", 0, 0, {0}},         {".", 0, 0, {0}},
    {"D001", 0, 4, {1}},       {"D120", 0, 4, {1}},      {"A390", 0, 0, {0}},
    {"<", 0, 0, {0}},          {"A504", 0, 4, {0}},      {"<", 0, 0, {0}},
    {"A103", 12, 8, {0}},      {"<", 0, 0, {0}},         {"A027", 0, 0, {0}},
    {"<", 0, 0, {0}},          {"A528", 4, 0, {1}},      {"<", 0, 0, {0}},
    {"A035", 0, 4, {0}},       {"<", 0, 0, {0}},         {"A000", 4, 4, {0}},
    {"D003", 4, 0x14, {0, 0xc0, 0x72, 0x82, 3}},         {"D107", 0, 4, {1}},
    {"D400", 0x4c, 0xc04, {0}}, {"<", 0, 0, {0}},        {"A385", 0, 4, {0}},
    {"<", 0, 0, {0}},          {"A525", 0, 4, {0}},      {"D561", 0x1044, 4, {1}},
    {"<", 0, 0, {0}},          {".", 0, 0, {0}},         {"D110", 0, 4, {1}},
    {"D002", 0, 0, {0}},       {"D572", 4, 4, {0}},      {"D576", 4, 0, {0}},
    {"D563", 0x4c, 4, {1}},    {"D122", 0, 4, {0}},
};
#define LINES ((int)(sizeof(start) / sizeof(start[0])))

static struct {
    /* what it is */
    int off_at, call_context;
    int quits; /* the line from which on it says nothing more; 0: none */
    bool silent, no_service, no_alloc, no_initialized, no_answer, dies_in_service, no_base, no_agent,
        stuck, chatty;
    /* where it is */
    bool hello, alloc_ep, service_ep, has_shmem, served, released, idle, dead;
    int line;          /* of the start, plus one; 0: not begun */
    int open[4], nest; /* its calls that wait for their answer: their lines */
    u32 at[4], next;   /* where those are, and the next one goes */
    u32 ap_at[4], ap_len[4];
    int ap; /* the AP's calls that wait for theirs */
    bool late; /* its one call after the release is not answered */
    u64 q[64];
    u8 q_ep[64];
    int q_r, q_w;
    u8 *cpu, *ram; /* the shared memory as the AP's caches and as the firmware have it */
} fw[2];

static u32 ps[0x18000 / 4], control[2];
static u64 now;
static int saves, cur;
static bool lowered_unsaved;
struct fw_version_info os_firmware = {V27_2, "iBoot-27.2"};
u32 chip_id = T8142;
void *adt;

static void pipes_off(int j)
{
    for (int k = 0; k < 7; k++)
        ps[pipe_[j][k] / 4] = 0x30f;
}

static void event(int j, int what)
{
    if (fw[j].off_at == what)
        pipes_off(j);
}

void sim_barrier(void) {}
void udelay(u32 us) { now += us; }
u64 get_ticks(void) { return now; }
u64 ticks_to_usecs(u64 t) { return t; }
u64 timeout_calculate(u32 us) { return now + us; }
bool timeout_expired(u64 t) { return now++ >= t; }
void iodev_console_flush(void) { saves++; lowered_unsaved = false; }

static int port_asc(u64 pa) { return pa == asc_pa[0] ? 0 : pa == asc_pa[1] ? 1 : -1; }

u32 read32(u64 pa)
{
    int j = port_asc(pa);

    if (j >= 0) {
        assert(((ps[words[j][0] / 4] >> 4) & 0xf) >= 4); /* 6 */
        return control[j];
    }
    assert(pa >= PS && pa < PS + sizeof(ps));
    return ps[(pa - PS) / 4];
}

void write32(u64 pa, u32 val)
{
    int j = port_asc(pa);
    u32 off = pa - PS, actual;

    assert(j < 0); /* only rtkit_idle_served() stops a CPU here */
    assert(pa >= PS && pa < PS + sizeof(ps));
    for (int p = 0; p < 2; p++)
        for (int k = 0; k < 7; k++)
            assert(off != pipe_[p][k]); /* 10 */
    assert(saves >= 2 && !lowered_unsaved); /* 5 */
    actual = val & 0xf;
    for (int p = 0; p < 2; p++)
        if (off == words[p][0] || off == words[p][2]) {
            assert(fw[p].idle); /* never under a running firmware */
            if (fw[p].stuck && off == words[p][0] && !actual)
                actual = 0xf;
            if (!actual && off == words[p][2])
                event(p, AT_POWER);
        }
    ps[off / 4] = (val & ~0xf0u & ~(3u << 8)) | actual << 4;
}

/* the ADT: node 10 + n is dcpext<n>, 20 + n its DART, 30 + n its dispext<n>, 40 the PMGR */
static int node_of(const char *path)
{
    if (!strncmp(path, "/arm-io/dispext", 15))
        return 30 + path[15] - '0';
    if (!strcmp(path, "/arm-io/pmgr"))
        return 40;
    if (!strncmp(path, "/arm-io/dcpext", 14))
        return 10 + path[14] - '0';
    if (!strncmp(path, "/arm-io/dart-dcpext", 19))
        return 20 + path[19] - '0';
    return -1;
}
int adt_path_offset(void *a, const char *path) { UNUSED(a); return node_of(path); }
int adt_path_offset_trace(void *a, const char *path, int *out)
{
    UNUSED(a);
    return out[0] = node_of(path);
}
int adt_get_reg(void *a, int *path, const char *name, int idx, u64 *base, u64 *size)
{
    UNUSED(a);
    assert(!strcmp(name, "reg"));
    if (idx) {
        assert(idx == 4 && path[0] >= 30 && path[0] < 32);
        *base = 0x382700000;
        *size = 0x114000;
        return 0;
    }
    assert(path[0] >= 10 && path[0] < 12);
    *base = asc_pa[path[0] - 10] - 0x44;
    *size = 0x4000;
    return 0;
}
/* bwr-agent and the ports' interrupts in it, as this Mac's */
const void *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    static const u8 agents[] =
        "\1\0\0\1\x3e\0\0\0" "DISP_INT\0\0\0\0\0\0\0\0"
        "\1\0\3\4\x4d\0\0\0" "DISP_EXT0\0\0\0\0\0\0\0"
        "\1\0\4\5\x43\0\0\0" "DISP_EXT1\0\0\0\0\0\0";

    UNUSED(a);
    assert(node == 40 && !strcmp(name, "bwr-agent") && sizeof(agents) == 72);
    *len = sizeof(agents);
    return agents;
}
bool adt_is_compatible(void *a, int node, const char *name)
{
    UNUSED(a);
    UNUSED(node);
    return !strcmp(name, "iommu-mapper");
}
int sim_prop(int node, const char *name, void *val, size_t size)
{
    assert(node >= 20);
    if (node == 40) {
        assert(!strcmp(name, "AAPL,phandle") && size == 4);
        *(u32 *)val = 0xbe;
    } else if (node >= 30) {
        assert(!strcmp(name, "function-bw_req_interrupt0") && size == 12);
        memcpy(val, (const u32[]){0xbe, 0x42495251, node == 31 ? 0x43 : 0x4d}, size);
        if (fw[node - 30].no_agent)
            ((u32 *)val)[2]++;
    } else if (!strcmp(name, "reg")) {
        assert(size == 4);
        *(u32 *)val = 23;
    } else {
        assert(!strcmp(name, "vm-base") && size == 8);
        if (fw[node - 20].no_base)
            return -1;
        *(u64 *)val = VM_BASE;
    }
    return 0;
}

asc_dev_t *asc_init(const char *path)
{
    static asc_dev_t a[2];
    int j = node_of(path) - 10;

    a[j].port = j;
    return &a[j];
}
bool asc_recv(asc_dev_t *a, struct asc_message *m)
{
    if (fw[a->port].q_r == fw[a->port].q_w)
        return false;
    m->msg0 = fw[a->port].q[fw[a->port].q_r];
    m->msg1 = fw[a->port].q_ep[fw[a->port].q_r++];
    return true;
}

dart_dev_t *dart_init_adt_display(const char *path, int inst, int sid)
{
    static dart_dev_t d[2];
    int j = node_of(path) - 20;

    assert(!inst && sid == 23);
    d[j].port = j;
    return &d[j];
}
void *dart_translate_silent(dart_dev_t *d, u64 iova)
{
    UNUSED(d);
    return iova == VM_BASE + SZ_32M ? &now : NULL; /* 8: one page is taken */
}
iova_domain_t *iovad_init(u64 start, u64 end)
{
    static iova_domain_t i;

    assert(start == VM_BASE + SZ_32M && end == VM_BASE + 2 * SZ_32M);
    i = (iova_domain_t){start, end};
    return &i;
}
bool iova_reserve(iova_domain_t *d, u64 iova, size_t n)
{
    assert(iova == d->start && n == SZ_16K);
    d->start += n;
    return true;
}

/* The session.  Memory crosses between the AP and the firmware only through the cache calls. */
static void say(int j, u8 ep, u64 msg)
{
    assert(fw[j].q_w < 64);
    fw[j].q_ep[fw[j].q_w] = ep;
    fw[j].q[fw[j].q_w++] = msg;
}

rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *a, dart_dev_t *d, iova_domain_t *i, void *s,
                        bool sram)
{
    static rtkit_dev_t r[2];

    assert(name[6] - '0' == a->port && a->port == d->port && i->start == DVA && !s && !sram);
    r[a->port].port = a->port;
    return &r[a->port];
}
bool rtkit_boot_timed(rtkit_dev_t *r, u32 us)
{
    int j = r->port;

    assert(us && !fw[j].hello && fw[j].q_r == fw[j].q_w); /* one session, nothing old in it */
    now += 1000;
    if (fw[j].silent)
        return false;
    fw[j].hello = true;
    event(j, AT_START);
    return true;
}
bool rtkit_has_endpoint(rtkit_dev_t *r, u32 ep)
{
    return ep == 0x37 ? !fw[r->port].no_service : ep == 0x2d && !fw[r->port].no_alloc;
}
bool rtkit_start_ep(rtkit_dev_t *r, u8 ep)
{
    int j = r->port;

    assert(fw[j].hello && rtkit_has_endpoint(r, ep));
    if (ep == 0x2d) {
        assert(!fw[j].service_ep);
        fw[j].alloc_ep = true;
    } else {
        assert(fw[j].alloc_ep || fw[j].no_alloc);
        fw[j].service_ep = true;
    }
    return true;
}
bool rtkit_alloc_buffer(rtkit_dev_t *r, struct rtkit_buffer *b, size_t n)
{
    int j = r->port;

    assert(n == SHMEM && !b->bfr);
    fw[j].cpu = aligned_alloc(SZ_16K, n); /* zero for the AP, and not yet for the firmware */
    memset(fw[j].cpu, 0, n);
    fw[j].ram = malloc(n);
    memset(fw[j].ram, 0xa5, n);
    *b = (struct rtkit_buffer){fw[j].cpu, DVA, n};
    return true;
}

static u8 *ram_of(void *p, size_t n)
{
    for (int j = 0; j < 2; j++)
        if (fw[j].cpu && (u8 *)p >= fw[j].cpu && (u8 *)p + n <= fw[j].cpu + SHMEM)
            return fw[j].ram + ((u8 *)p - fw[j].cpu);
    abort();
}
void dc_cvac_range(void *p, size_t n) { memcpy(ram_of(p, n), p, n); }
void dc_ivac_range(void *p, size_t n)
{
    assert(!((uintptr_t)p % 64)); /* aura's does not start at the line's start by itself */
    memcpy(p, ram_of(p, n), n);
}

static void header(u8 *p, const struct line *l)
{
    for (int i = 0; i < 4; i++)
        p[i] = l->tag[3 - i];
    memcpy(p + 4, &l->in, 4);
    memcpy(p + 8, &l->out, 4);
}

/* A call of the firmware's.  In the service's start: in context 0, one after the other's packet. */
static void call(int j, const struct line *l, int c)
{
    u32 len = 12 + l->in + l->out, at = fw[j].next;
    u8 *p = fw[j].ram + area[c] + at;

    header(p, l);
    memset(p + 12, 0x77, l->in + l->out);
    if (!strcmp(l->tag, "D401"))
        memcpy(p + 12, "SUMPTemperature", 16);
    if (!strcmp(l->tag, "D124")) /* its default, after the name and the count */
        memcpy(p + 12 + 64, "\1\0\0\0\2\0\0\0", 8);
    fw[j].at[fw[j].nest] = at;
    fw[j].next += (len + 0x10 + 0xf) & ~0xfu; /* not at a cache line's start */
    say(j, 0x37, 2 | c << 8 | (u64)at << 16 | (u64)len << 32);
}

/* What it does next in the service's start, up to where it waits. */
static void go_on(int j)
{
    while (!fw[j].dead) {
        int i = fw[j].line - 1;

        if (fw[j].quits && fw[j].line >= fw[j].quits)
            return;
        if (i == LINES) { /* the end: the pipes go off, then the start's answer */
            assert(!fw[j].nest && fw[j].ap == 1);
            if (!fw[j].served) {
                event(j, AT_SERVICE);
                fw[j].served = true;
            }
            if (fw[j].dies_in_service)
                fw[j].dead = true;
        } else if (start[i].tag[0] == 'D') {
            fw[j].line++;
            fw[j].open[fw[j].nest] = i;
            call(j, &start[i], 0);
            fw[j].nest++;
            return;
        } else if (start[i].tag[0] != '<') {
            return; /* 'A' or '.': for the AP to call or to answer */
        } else {
            fw[j].line++;
        }
        /* the AP's innermost call is answered, in place */
        u32 *out_len = (u32 *)(fw[j].ram + fw[j].ap_at[--fw[j].ap] + 8);
        u8 *out = fw[j].ram + fw[j].ap_at[fw[j].ap] + fw[j].ap_len[fw[j].ap] - *out_len;
        for (u32 k = 0; k < *out_len; k++)
            assert(out[k] == 0xff);
        if (*out_len)
            out[0] = 1;
        say(j, 0x37, 2 | 0x40 | (fw[j].ap ? 0 : 2) << 8);
        return;
    }
}

/* The AP's answer to the firmware's innermost call. */
static void answered(int j, const struct line *l, int c)
{
    const u8 *out = fw[j].ram + area[c] + fw[j].at[fw[j].nest] + 12 + l->in;

    for (u32 i = 0; i < l->out; i++) {
        u8 want = i < sizeof(l->answer) ? l->answer[i] : 0;

        if (!strcmp(l->tag, "D003") && j && i < 3)
            want = i == 2 ? 0x73 : 0; /* the other port's register: 0x382730000 */
        assert(out[i] == want);
    }
    fw[j].next = fw[j].at[fw[j].nest];
}

static const struct line hotplug = {"D575", 0x58, 0x4c, {0}};
static const struct line off = {"A550", 4, 0, {0}}, begin = {"A451", 0, 4, {0}};

/* The AP's call: where it may come, and as it was recorded. */
static void called(int j, u64 msg)
{
    const struct line *l = !fw[j].line ? &begin : fw[j].served ? &off : &start[fw[j].line - 1];
    u32 at = msg >> 16 & 0xffff, len = msg >> 32, end = 0;
    u8 want[12], *p = fw[j].ram + at;

    assert((msg >> 8 & 0xf) == (fw[j].ap ? 0u : 2u)); /* inside of an answer: in its context */
    assert(l->tag[0] == 'A' && len == 12 + l->in + l->out && at + len <= 0x8000 && !(at % 64));
    if (fw[j].ap) /* over no other's packet */
        end = fw[j].ap_at[fw[j].ap - 1] + fw[j].ap_len[fw[j].ap - 1];
    assert(at >= end);
    header(want, l);
    assert(!memcmp(p, want, 12));
    if (l == &off)
        assert(!memcmp(p + 12, "\0\0\xaa\xaa", 4));
    else
        for (u32 i = 0; i < l->in; i++)
            assert(p[12 + i] == l->answer[i]);
    fw[j].ap_at[fw[j].ap] = at;
    fw[j].ap_len[fw[j].ap++] = len;
    if (l != &off) {
        fw[j].line++;
        go_on(j);
        return;
    }
    assert(!fw[j].released);
    fw[j].released = true;
    fw[j].ap--;
    if (fw[j].no_answer)
        return;
    event(j, AT_RELEASE);
    say(j, 0x37, 2 | 0x40 | 2 << 8);
    fw[j].late = true;
    call(j, &hotplug, fw[j].call_context);
}

bool rtkit_send(rtkit_dev_t *r, const struct rtkit_message *m)
{
    int j = r->port;

    assert(fw[j].hello && fw[j].service_ep && !fw[j].idle && m->ep == 0x37);
    if (fw[j].dead)
        return true; /* the mailbox takes it all the same */
    if ((m->msg & 0xf) == 0) {
        assert(m->msg == (4 << 4 | DVA << 16) && !fw[j].has_shmem);
        for (int i = 0; i < SHMEM; i++)
            assert(!fw[j].ram[i]); /* 12 */
        fw[j].has_shmem = true;
        if (!fw[j].no_initialized)
            say(j, 0x37, 1);
        return true;
    }
    assert((m->msg & 0xf) == 2 && fw[j].has_shmem && !fw[j].no_initialized);
    if (!(m->msg & 0x40)) {
        called(j, m->msg);
    } else if (fw[j].late) {
        assert(m->msg == (2 | 0x40 | (u64)fw[j].call_context << 8));
        answered(j, &hotplug, fw[j].call_context);
        fw[j].late = false;
    } else { /* an answer: with none of the AP's calls still to come inside of it */
        assert(m->msg == (2 | 0x40) && fw[j].nest);
        answered(j, &start[fw[j].open[--fw[j].nest]], 0);
        if (fw[j].line <= LINES && start[fw[j].line - 1].tag[0] == '.')
            fw[j].line++;
        else
            assert(fw[j].line > LINES || start[fw[j].line - 1].tag[0] != 'A');
        go_on(j);
    }
    return true;
}
int rtkit_recv(rtkit_dev_t *r, struct rtkit_message *m)
{
    int j = r->port;

    assert(fw[j].hello && !fw[j].idle);
    now += 5;
    if (fw[j].q_r == fw[j].q_w) {
        if (fw[j].chatty) {
            m->ep = 0x2d;
            m->msg = 0x5000;
            return 1;
        }
        return fw[j].dead ? -1 : 0;
    }
    m->ep = fw[j].q_ep[fw[j].q_r];
    m->msg = fw[j].q[fw[j].q_r++];
    return 1;
}
bool rtkit_idle_served(rtkit_dev_t *r)
{
    int j = r->port;

    assert(fw[j].hello && !fw[j].idle);
    if (fw[j].dead || fw[j].nest || fw[j].ap || fw[j].late)
        return false; /* 11 */
    fw[j].idle = true;
    control[j] = 0;
    event(j, AT_IDLE);
    if (fw[j].served)
        event(j, AT_IDLE_SERVED);
    return true;
}

static void sim_printf(const char *fmt, ...)
{
    (void)fmt;
}
#define printf(...) (cur >= 0 ? sim_printf(__VA_ARGS__) : (void)0)
#include "hv/windows/hv_s2r_extoff_t8142.c"
#undef printf

static void fresh(void)
{
    for (int j = 0; j < 2; j++) {
        free(fw[j].cpu);
        free(fw[j].ram);
    }
    memset(fw, 0, sizeof(fw));
    memset(ext, 0, sizeof(ext));
    memset(ps, 0, sizeof(ps));
    now = 1;
    saves = 0;
    for (int j = 0; j < 2; j++) {
        for (int k = 0; k < 4; k++)
            ps[words[j][k] / 4] = 1u << 28 | 0xff;
        for (int k = 0; k < 7; k++)
            ps[pipe_[j][k] / 4] = 0x3ff;
        control[j] = 0x10;
        say(j, 0x37, 0x1234); /* left from the boot loader's time */
    }
}

static int left(int j)
{
    int n = 0;

    for (int k = 0; k < 7; k++)
        n += !!(ps[pipe_[j][k] / 4] & 0xf0);
    return n;
}

/* The run, and what holds after every one of them. */
static void run(const char *val)
{
    hv_s2r_extoff_set(val);
    hv_s2r_extoff_boot();
    assert(now < 30000000); /* 1: well inside the stage's watchdog */
    for (int j = 0; j < 2; j++) {
        assert(!!(control[j] & 0x10) == !fw[j].idle);
        assert(fw[j].idle || ((ps[words[j][0] / 4] >> 4) & 0xf) == 0xf);
        for (int k = 0; k < 4; k++) /* what was lowered is back */
            assert((ps[words[j][k] / 4] & 0xff) == 0xff && (ps[words[j][k] / 4] & 1u << 28));
        if (val[j] == '0')
            assert(!fw[j].hello);
    }
}

int main(void)
{
    static const int contexts[] = {0, 1, 3, 4, 5, 7};

    /* off: not one access */
    fresh();
    run("00");
    run("nonsense");
    assert(!saves && !fw[0].hello && !fw[1].hello && now == 1);

    /* each cause: off when what lowers the pipes was in the session */
    for (int off_at = NEVER; off_at <= AT_POWER; off_at++)
        for (unsigned int c = 0; c < ARRAY_SIZE(contexts); c++) {
            fresh();
            for (int j = 0; j < 2; j++) {
                fw[j].off_at = off_at;
                fw[j].call_context = contexts[c];
            }
            run("11");
            for (int j = 0; j < 2; j++) {
                assert(fw[j].idle && fw[j].served && fw[j].released);
                assert(left(j) == (off_at == NEVER ? 7 : 0));
            }
            assert(saves == (off_at == NEVER || off_at == AT_POWER ? 3 : 1));
        }

    /* one port only */
    fresh();
    fw[0].off_at = fw[1].off_at = AT_SERVICE;
    run("01");
    assert(left(0) == 7 && !left(1) && !fw[0].hello && fw[1].idle);

    /* 1, 2, 3, 4, 14: one port in trouble, the other one done all the same */
    for (int trouble = 0; trouble < 10; trouble++)
        for (int j = 0; j < 2; j++) {
            bool lost = trouble == 0 || trouble == 5 || trouble == 6;

            fresh();
            fw[0].off_at = fw[1].off_at = AT_IDLE;
            fw[j].silent = trouble == 0;
            fw[j].no_service = trouble == 1;
            fw[j].no_alloc = trouble == 2;
            fw[j].no_initialized = trouble == 3;
            fw[j].no_answer = trouble == 4;
            fw[j].dies_in_service = trouble == 5;
            fw[j].no_base = trouble == 6;
            fw[j].chatty = trouble == 7;
            fw[j].no_agent = trouble == 9;
            if (trouble == 8) {
                fw[j].off_at = NEVER;
                fw[j].stuck = true;
            }
            run("11");
            assert(fw[!j].idle && !left(!j));
            assert(fw[j].idle == !lost);
            assert(!!left(j) == (trouble == 8 || lost));
            assert(fw[j].hello == (trouble != 0 && trouble != 6));
            assert(fw[j].served == (trouble == 2 || trouble == 4 || trouble == 5 || trouble >= 7) ||
                   trouble == 9);
            assert(trouble != 9 || !fw[j].service_ep);
        }

    /* 13: it stops talking, wherever: given up in time, nothing more called, never stopped */
    for (int quits = 2; quits <= LINES + 1; quits++) {
        fresh();
        fw[0].off_at = fw[1].off_at = AT_SERVICE;
        fw[0].quits = quits;
        run("11");
        assert(!fw[0].idle && !fw[0].released && left(0) == 7);
        assert(fw[1].idle && !left(1));
    }

    /* a firmware whose calls are not known is sent none */
    fresh();
    fw[0].off_at = fw[1].off_at = AT_IDLE;
    os_firmware.version = V27_0;
    run("11");
    assert(fw[0].idle && !fw[0].service_ep && fw[1].idle && !left(1));
    os_firmware.version = V27_2;

    /* 6: a port without power, or stopped, is not touched */
    fresh();
    ps[words[0][0] / 4] = 1u << 28 | 0xf;
    control[1] = 0;
    hv_s2r_extoff_set("11");
    hv_s2r_extoff_boot();
    assert(!fw[0].hello && !fw[1].hello);
    /* idle under AUTO is power enough */
    fresh();
    ps[words[0][0] / 4] = 1u << 28 | 0x4f;
    hv_s2r_extoff_set("10");
    hv_s2r_extoff_boot();
    assert(fw[0].idle && !fw[1].hello);

    fresh();
    for (int j = 0; j < 2; j++) {
        free(fw[j].cpu);
        free(fw[j].ram);
    }
    puts("ok");
    return 0;
}
"""


def build_and_run(tmp_path, source, *more):
    src = tmp_path / "harness.c"
    src.write_text(source)
    exe = tmp_path / "harness"
    subprocess.run([*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all", *more, str(src),
                    "-o", str(exe)], check=True, stdin=subprocess.DEVNULL)
    out = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert out.returncode == 0 and out.stdout == "ok\n", out.stdout[-2000:] + out.stderr[-4000:]


def test_every_pair_of_firmwares(tmp_path):
    build_and_run(tmp_path, ORDER, f"-I{WIN}", str(WIN / "hv_s2r_extoff.c"))


def test_the_platforms_part_against_a_firmware(tmp_path):
    """The real files, with every header of the rest of aura replaced by STUBS."""
    src = tmp_path / "src"
    win = src / "hv/windows"
    win.mkdir(parents=True)
    (tmp_path / "build").mkdir()
    (tmp_path / "build/build_cfg.h").write_text("")
    (src / "stubs.h").write_text(STUBS)
    glue = (WIN / "hv_s2r_extoff_t8142.c").read_text()
    for name in re.findall(r'#include "\.\./\.\./(\w+\.h)"', glue):
        (src / name).write_text('#include "stubs.h"\n')
    (win / "string.h").write_text("#include_next <string.h>\n")
    for name in ("hv_s2r_extoff_t8142.c", "hv_s2r_extoff.c", "hv_s2r_extoff.h",
                 "hv_s2r_t8142_dispext.c", "hv_s2r_t8142_dispext.h", "hv_s2r_t8142.h",
                 "hv_s2r_t8142_ps.h"):
        shutil.copy(WIN / name, win / name)
    build_and_run(tmp_path, PLATFORM, f"-I{src}", str(win / "hv_s2r_extoff.c"),
                  str(win / "hv_s2r_t8142_dispext.c"))


def test_the_line_is_an_opt_in_of_the_windows_stage2():
    payload = (REPO / "src/payload.c").read_text()
    names = payload[payload.index("config_names[] = {"):]
    names = names[:names.index("};")]
    guarded = re.search(r"#if defined\(AURA_WINDOWS\) && defined\(ESP_STAGE2\)(.*?)#endif", names,
                        re.S)
    assert guarded and '"winextoff="' in guarded.group(1)
    assert names.count('"winextoff="') == 1
    assert payload.count("hv_s2r_extoff_set(val);") == 1


def test_it_runs_before_the_storage_controller_is_handed_over():
    payload = (REPO / "src/payload.c").read_text()
    assert payload.count("hv_s2r_extoff_boot();") == 1
    run = payload.index("hv_s2r_extoff_boot();")
    assert run < payload.index("hv_nvme_shutdown_for_guest()", run) < \
        payload.index("hv_boot_windows_mu_standalone(mu_img,", run)
