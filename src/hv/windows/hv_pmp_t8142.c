/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * T8142 (J815) EL2 PMP bring-up for the Windows guest.
 *
 * The same role as hv_pmp_j804.c on T8152: start the PMP before the guest so the camera ISP's
 * PMP_CTRL_SET and its clock and bandwidth votes reach a live PMP, then service the PMP for the
 * whole session. The protocol is the one Linux's apple_pmp speaks on this Mac (pmp.rs, rtkit.c);
 * only the transport differs from J804:
 *
 *   - mailbox: the standard ascwrap-v6 ASC mailbox (asc.c), not the T8152 post-office one;
 *   - DART: dart-pmp SID 0 (the ADT mapper), taken fresh with a three-table walk so the DVAs sit at
 *     the ADT vm-base (1 TiB), as Linux's DMA window has them (its DART reports AS 42 -> 42).
 *
 * Steps:
 *   1. Resources from the ADT: /arm-io/pmp (ascwrap-v6), its iop-pmp-nub (SRAM region-base/size),
 *      /arm-io/dart-pmp (dart,t8110) and the mapper SID the PMP's iommu-parent names.
 *   2. Program the dart-pmp DAPF, power the PMP and its DART. Refuse if the ASC CPU already runs.
 *   3. Patch the SRAM boot-argument records (+0x22c offset, +0x230 size): BDID, DVID, PMC_,
 *      PMCV, PMCB, the set Linux patches from the DT on this Mac.
 *   4. An 8 MiB EL2 pool (Normal-NC, never guest-mapped: guest RAM starts above the heap) mapped
 *      at vm-base on SID 0.
 *   5. Start the ASC CPU, run the polled RTKit v12 boot: HELLO, EPMAP, the system endpoints Linux
 *      starts (crashlog, syslog, debug, ioreport, CoreAnalytics with its buffer, oslog, tracekit),
 *      IOP/AP power ON, then endpoint 0x20.
 *   6. Endpoint 0x20: GET_IOVA_TABLE (bare ACK: this Mac has no pio-ranges), MALLOC, FREE, SET_BUF,
 *      REGISTER_IOREG (values from the live ADT iop-pmp-nub, the source of Linux's
 *      apple,tunable-* DT properties), SET_IOREG, UPDATE_IOREG -> CONFIRM_IOREG.
 *
 * Runs on every T8142 standalone boot (hv_boot_windows_mu_standalone()).
 */

#include "hv_pmp_t8142.h"
#include "adt.h"
#include "asc.h"
#include "dapf.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "malloc.h"
#include "memory.h"
#include "pmgr.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define PMP_PATH      "/arm-io/pmp"
#define PMP_NUB_PATH  "/arm-io/pmp/iop-pmp-nub"
#define PMP_DART_PATH "/arm-io/dart-pmp"
#define PMP_MAPPER    PMP_DART_PATH "/mapper-pmp"

#define PMP_POOL_SZ (8UL << 20)

#define PMP_BOOTARGS_OFF  0x22CUL
#define PMP_BOOTARGS_SIZE 0x230UL

#define ASC_CPU_CONTROL 0x44
#define ASC_CPU_STATUS  0x48

#define RTKIT_EP_MGMT          0U
#define RTKIT_EP_CRASHLOG      1U
#define RTKIT_EP_SYSLOG        2U
#define RTKIT_EP_DEBUG         3U
#define RTKIT_EP_IOREPORT      4U
#define RTKIT_EP_COREANALYTICS 7U
#define RTKIT_EP_OSLOG         8U
#define RTKIT_EP_TRACEKIT      0xAU
#define PMP_ENDPOINT           0x20U

#define MGMT_TYPE                  GENMASK(59, 52)
#define MGMT_MSG_HELLO             1ULL
#define MGMT_MSG_HELLO_ACK         2ULL
#define MGMT_MSG_START_EP          5ULL
#define MGMT_MSG_IOP_PWR_STATE     6ULL
#define MGMT_MSG_IOP_PWR_STATE_ACK 7ULL
#define MGMT_MSG_EPMAP             8ULL
#define MGMT_MSG_AP_PWR_STATE      0xBULL
#define RTKIT_PWR_STATE_ON         0x20ULL
#define RTKIT_PWR_STATE_INIT       0x220ULL

#define MSG_BUF_REQ      1ULL
#define MSG_BUF_REQ_SIZE GENMASK(51, 44)
#define MSG_BUF_REQ_IOVA GENMASK(41, 0)

#define SYSLOG_LOG       5ULL
#define SYSLOG_INIT      8ULL
#define SYSLOG_N_ENTRIES GENMASK(7, 0)
#define SYSLOG_MSG_SIZE  GENMASK(31, 24)

#define CA_TYPE           GENMASK(55, 54)
#define CA_UNIT_1M        BIT(53)
#define CA_UNIT_4K        BIT(52)
#define CA_COUNT          GENMASK(51, 44)
#define CA_IOVA           GENMASK(43, 0)
#define CA_EVENT_ID       GENMASK(47, 32)
#define CA_BUFFER_REQUEST 0ULL
#define CA_BUFFER_REPLY   1ULL
#define CA_EVENT          2ULL
#define CA_EVENT_ACK      3ULL

#define PMP_OPC_SHIFT          48
#define PMP_OPC_ACK            1ULL
#define PMP_OPC_GET_IOVA_TABLE 0x10ULL
#define PMP_OPC_MALLOC         0x12ULL
#define PMP_OPC_FREE           0x14ULL
#define PMP_OPC_SET_BUF        0x30ULL
#define PMP_OPC_REGISTER_IOREG 0x32ULL
#define PMP_OPC_SET_IOREG      0x34ULL
#define PMP_OPC_UPDATE_IOREG   0x36ULL
#define PMP_OPC_CONFIRM_IOREG  0x37ULL
#define PMP_IOVA_MASK          0xFFFFFFFFFFFFULL

#define PMP_MAX_ALLOCS 256
#define PMP_MAX_IOREGS 2048

struct pmp_alloc_entry {
    u64 dva;
    u64 pa;
    u32 size;
    u32 cap;
    bool active;
};

/* nub properties that are node bookkeeping, not values: the DT Linux uses carries none of them. */
static const char *const pmp_nub_skip[] = {
    "AAPL,phandle", "compatible",  "coredump-enable", "firmware-name", "name",
    "pre-loaded",   "region-base", "region-size",     "segment-names", "segment-ranges",
};

static bool pmp_prepared;
/*
 * pmp_ready: the start completed (endpoint 0x20 started, no crash). Only this is reported as a
 * running PMP: hv_pmp_t8142_running(), /chosen/aura,windows-pmp-v1 and the HVC running bits.
 * pmp_service_active: EL2 services the mailbox from the tick and the WFI exit. Also set after a
 * failed start while the ASC CPU still runs, so its mailbox keeps draining.
 */
static bool pmp_ready;
static bool pmp_service_active;
static asc_dev_t *pmp_asc;
static u64 pmp_asc_cpu;
static dart_dev_t *pmp_dart;
static u64 pmp_sram_base, pmp_sram_size;
static u64 pmp_dva_base;
static u8 *pmp_pool;
static u64 pmp_pool_off;
static u64 pmp_value_buf_dva;
static int pmp_nub_node = -1;
static struct pmp_alloc_entry pmp_allocs[PMP_MAX_ALLOCS];
static u32 *pmp_ioreg_lens;
static u32 pmp_ioreg_count, pmp_ioreg_hits, pmp_ioreg_misses;
static u32 pmp_poll_rx, pmp_unk_count, pmp_send_fail;
static u64 pmp_ep_bitmap;
static bool pmp_iop_ready, pmp_ap_ready, pmp_crashed;
static u64 pmp_syslog_dva;
static u32 pmp_syslog_size, pmp_syslog_entries, pmp_syslog_msg_size;
static u32 pmp_syslog_lines;
/* Guest-readable start diagnostics (HV_WINDOWS_PMP_DIAG_CALL): where the start stopped, what came
 * back. */
static u32 pmp_stage;
static u32 pmp_boot_rx;
static u32 pmp_started_seen;
static char pmp_last_syslog[96];
/*
 * The PMP report status word as EL2 reads it (the guest's camera driver reads the same word). It
 * sits at +0x10 in the PMP report page (on T8132 Linux's DT names the same page, at the same
 * address, apple,t8132-pmp-v2-report). The T8142 ADT lists that page as /arm-io/pmgr reg[41]
 * (0x20000 bytes) on J704, J813 and J815. If that reg is missing or has another size, the tick
 * skips the read.
 */
#define PMP_REPORT_PATH       "/arm-io/pmgr"
#define PMP_REPORT_REG        41
#define PMP_REPORT_REG_SIZE   0x20000UL
#define PMP_REPORT_STATUS_OFF 0x10UL
static u64 pmp_report_pa;
static u64 pmp_report_word;
/*
 * T8142's primary tick runs at 1 Hz (slow_primary_tick), far too slow for a PMP that waits on each
 * answer; Linux answers every mailbox interrupt. So the mailbox is also serviced from the guest's
 * WFI exit, off the big lock, as the MTP's is (mtp_handoff.c): one servicer at a time (pmp_busy),
 * at most every millisecond, silent (pmp_quiet holds back printf off the lock).
 */
static u32 pmp_busy;
static u64 pmp_next_idle_poll;
static bool pmp_quiet;
#define PMP_LOG(...)                                                                               \
    do {                                                                                           \
        if (!pmp_quiet)                                                                            \
            printf(__VA_ARGS__);                                                                   \
    } while (0)
/* Diag x1 [15:11]: why the dart-pmp step stopped (PMP_DART_*). */
static u32 pmp_dart_bits;
#define PMP_DART_LOCKED BIT(0) /* firmware locked TTBR/TCR: inherited tables used */
#define PMP_DART_INIT_FAIL                                                                         \
    BIT(1) /* no usable DART (locked: stream not translating through a root) */
#define PMP_DART_3T_FAIL  BIT(2) /* unlocked: could not switch to three tables */
#define PMP_DART_MAP_FAIL BIT(3) /* pool map/translate check failed */
static u32 pmp_report_reads, pmp_report_faults;

bool hv_pmp_t8142_running(void)
{
    return pmp_ready;
}

/* pmp_stage: the last start step reached (0 = not started: not T8142). */
enum {
    PMP_STAGE_NONE = 0,
    PMP_STAGE_RESOURCES = 1, /* ADT: dart-pmp SID/vm-base, nub region */
    PMP_STAGE_POWER = 2,     /* DAPF + PMGR power-up */
    PMP_STAGE_ASC = 3,       /* ASC mailbox init */
    PMP_STAGE_CPU_BUSY = 4,  /* ASC CPU already running */
    PMP_STAGE_BOOTARGS = 5,  /* SRAM boot-args patch */
    PMP_STAGE_MEMORY = 6,    /* EL2 heap for the pool */
    PMP_STAGE_DART = 7,      /* dart-pmp SID setup */
    PMP_STAGE_POOL_MAP = 8,  /* pool DVA mapping */
    PMP_STAGE_RTKIT = 9,     /* RTKit boot (HELLO .. endpoint 0x20) */
    PMP_STAGE_RUNNING = 10,  /* endpoint 0x20 started, CPU serviced every tick */
};

static bool pmp_send(u32 ep, u64 msg0)
{
    struct asc_message m = {.msg0 = msg0, .msg1 = ep};
    u64 deadline = timeout_calculate(pmp_service_active ? 2000 : 500000);
    while (!asc_can_send(pmp_asc)) {
        if (timeout_expired(deadline)) {
            pmp_send_fail++;
            return false;
        }
        udelay(10);
    }
    if (!asc_send(pmp_asc, &m)) {
        pmp_send_fail++;
        return false;
    }
    return true;
}

static bool pmp_recv(u64 *msg0, u32 *ep)
{
    struct asc_message m;
    if (!asc_recv(pmp_asc, &m))
        return false;
    *msg0 = m.msg0;
    *ep = m.msg1 & 0xFFU;
    return true;
}

static u64 pmp_pool_alloc(u32 size, u64 *out_pa)
{
    u32 aligned = ALIGN_UP(size ? size : 16U, SZ_16K);
    if (!pmp_pool || pmp_pool_off + aligned > PMP_POOL_SZ)
        return 0;
    u64 off = pmp_pool_off;
    pmp_pool_off += aligned;
    memset(pmp_pool + off, 0, aligned);
    sysop("dsb sy");
    if (out_pa)
        *out_pa = (u64)(pmp_pool + off);
    return pmp_dva_base + off;
}

static void *pmp_dva_to_host(u64 dva, u64 size)
{
    if (dva < pmp_dva_base || dva - pmp_dva_base > PMP_POOL_SZ ||
        size > PMP_POOL_SZ - (dva - pmp_dva_base))
        return NULL;
    return pmp_pool + (dva - pmp_dva_base);
}

static struct pmp_alloc_entry *pmp_find_alloc(u64 dva)
{
    for (int i = PMP_MAX_ALLOCS - 1; i >= 0; i--) {
        if (pmp_allocs[i].active && pmp_allocs[i].dva == dva)
            return &pmp_allocs[i];
    }
    return NULL;
}

static bool pmp_nub_skipped(const char *name)
{
    for (unsigned int i = 0; i < ARRAY_SIZE(pmp_nub_skip); i++) {
        if (!strcmp(name, pmp_nub_skip[i]))
            return true;
    }
    return false;
}

static u64 pmp_malloc(u32 sz)
{
    u32 aligned = ALIGN_UP(sz ? sz : 16U, SZ_16K);
    int best = -1, empty = -1;
    /* Reuse the smallest freed slot that fits before taking new pool space. */
    for (int i = 0; i < PMP_MAX_ALLOCS; i++) {
        if (pmp_allocs[i].active)
            continue;
        if (pmp_allocs[i].cap >= aligned) {
            if (best < 0 || pmp_allocs[i].cap < pmp_allocs[best].cap)
                best = i;
        } else if (!pmp_allocs[i].cap && empty < 0) {
            empty = i;
        }
    }
    if (best >= 0) {
        pmp_allocs[best].size = sz;
        pmp_allocs[best].active = true;
        memset((void *)pmp_allocs[best].pa, 0, pmp_allocs[best].cap);
        sysop("dsb sy");
        return pmp_allocs[best].dva;
    }
    if (empty < 0) {
        PMP_LOG("HV: T8142 PMP: allocation table full on MALLOC(%u)\n", sz);
        return 0;
    }
    u64 pa = 0;
    u64 dva = pmp_pool_alloc(sz, &pa);
    if (!dva) {
        PMP_LOG("HV: T8142 PMP: pool exhausted on MALLOC(%u)\n", sz);
        return 0;
    }
    pmp_allocs[empty] = (struct pmp_alloc_entry){dva, pa, sz, aligned, true};
    return dva;
}

static void pmp_handle_ep20(u64 msg)
{
    u64 opc = (msg >> PMP_OPC_SHIFT) & 0xFFULL;
    u64 reply = 0;

    switch (opc) {
        case PMP_OPC_GET_IOVA_TABLE:
            /* No apple,pio-ranges for this PMP (as on J804 and in the J815 Linux DT). */
            reply = (PMP_OPC_GET_IOVA_TABLE | PMP_OPC_ACK) << PMP_OPC_SHIFT;
            break;

        case PMP_OPC_MALLOC: {
            u64 dva = pmp_malloc((u32)(msg & 0xFFFFFFULL));
            if (!dva)
                return;
            reply = ((PMP_OPC_MALLOC | PMP_OPC_ACK) << PMP_OPC_SHIFT) | (dva & PMP_IOVA_MASK);
            break;
        }

        case PMP_OPC_FREE: {
            struct pmp_alloc_entry *e = pmp_find_alloc(msg & PMP_IOVA_MASK);
            if (e)
                e->active = false;
            reply = (PMP_OPC_FREE | PMP_OPC_ACK) << PMP_OPC_SHIFT;
            break;
        }

        case PMP_OPC_SET_BUF: {
            struct pmp_alloc_entry *e = pmp_find_alloc(msg & PMP_IOVA_MASK);
            if (!e || e->size < 8)
                return;
            pmp_value_buf_dva = *(volatile u64 *)e->pa;
            reply = (PMP_OPC_SET_BUF | PMP_OPC_ACK) << PMP_OPC_SHIFT;
            break;
        }

        case PMP_OPC_REGISTER_IOREG: {
            struct pmp_alloc_entry *mb = pmp_find_alloc(msg & PMP_IOVA_MASK);
            if (!mb || mb->size < 0x44)
                return;
            u32 sz = *(volatile u32 *)(mb->pa + 0x40);
            if (sz == 0 && pmp_nub_node >= 0 && pmp_value_buf_dva) {
                char name[0x31];
                memcpy(name, (const void *)mb->pa, 0x30);
                name[0x30] = '\0';
                struct pmp_alloc_entry *vb = pmp_find_alloc(pmp_value_buf_dva);
                u32 prop_len = 0;
                const void *prop =
                    pmp_nub_skipped(name) ? NULL : adt_getprop(adt, pmp_nub_node, name, &prop_len);
                /* Missing or too large is answered as missing, which the firmware tolerates. */
                if (vb && prop && prop_len > 0 && prop_len <= vb->size) {
                    memcpy((void *)vb->pa, prop, prop_len);
                    sysop("dsb sy");
                    sz = prop_len;
                    pmp_ioreg_hits++;
                } else {
                    pmp_ioreg_misses++;
                }
            }
            if (pmp_ioreg_lens && pmp_ioreg_count < PMP_MAX_IOREGS)
                pmp_ioreg_lens[pmp_ioreg_count++] = sz;
            u64 idx = pmp_ioreg_count;
            reply = ((PMP_OPC_REGISTER_IOREG | PMP_OPC_ACK) << PMP_OPC_SHIFT) | (idx << 32) | sz;
            break;
        }

        case PMP_OPC_SET_IOREG: {
            u32 idx = (u32)(msg & 0xFFFFULL);
            u64 len = (pmp_ioreg_lens && idx < pmp_ioreg_count) ? pmp_ioreg_lens[idx] : 0;
            reply = ((PMP_OPC_SET_IOREG | PMP_OPC_ACK) << PMP_OPC_SHIFT) | len;
            break;
        }

        case PMP_OPC_UPDATE_IOREG:
            /* The firmware waits for this before publishing reports; no index or ACK bit. */
            reply = PMP_OPC_CONFIRM_IOREG << PMP_OPC_SHIFT;
            break;

        default:
            pmp_unk_count++;
            return;
    }

    pmp_send(PMP_ENDPOINT, reply);
}

static void pmp_syslog_line(u64 msg)
{
    u32 idx = (u32)(msg & 0xFFU);
    u32 entry = 0x20U + pmp_syslog_msg_size;
    if (!pmp_syslog_dva || !pmp_syslog_msg_size || idx >= pmp_syslog_entries ||
        (u64)(idx + 1) * entry > pmp_syslog_size)
        return;
    const char *base = pmp_dva_to_host(pmp_syslog_dva + (u64)idx * entry, entry);
    if (!base || pmp_syslog_lines >= 64)
        return;
    char ctx[25], line[129];
    u32 n = pmp_syslog_msg_size < 128 ? pmp_syslog_msg_size : 128;
    memcpy(ctx, base + 8, 24);
    ctx[24] = '\0';
    memcpy(line, base + 0x20, n);
    line[n] = '\0';
    for (u32 i = 0; i < n && line[i]; i++) {
        if (line[i] == '\n' || line[i] == '\r')
            line[i] = ' ';
    }
    pmp_syslog_lines++;
    PMP_LOG("HV: T8142 PMP syslog: %s: %s\n", ctx, line);
    strncpy(pmp_last_syslog, line, sizeof(pmp_last_syslog) - 1);
    pmp_last_syslog[sizeof(pmp_last_syslog) - 1] = '\0';
    if (strstr(line, "PMP started"))
        pmp_started_seen = 1;
}

static void pmp_buffer_request(u32 ep, u64 msg)
{
    u64 n4k = FIELD_GET(MSG_BUF_REQ_SIZE, msg);
    u64 iova = FIELD_GET(MSG_BUF_REQ_IOVA, msg);
    if (iova) {
        /* A firmware-placed buffer (its crashlog): acknowledge it as it is. */
        pmp_send(ep, msg);
        return;
    }
    if (!n4k)
        return;
    u64 dva = pmp_pool_alloc((u32)(n4k * 4096ULL), NULL);
    if (!dva)
        return;
    if (ep == RTKIT_EP_SYSLOG) {
        pmp_syslog_dva = dva;
        pmp_syslog_size = (u32)(n4k * 4096ULL);
    }
    pmp_send(ep, FIELD_PREP(MGMT_TYPE, MSG_BUF_REQ) | FIELD_PREP(MSG_BUF_REQ_SIZE, n4k) |
                     FIELD_PREP(MSG_BUF_REQ_IOVA, dva));
}

static void pmp_handle_mgmt(u64 msg)
{
    switch (FIELD_GET(MGMT_TYPE, msg)) {
        case MGMT_MSG_HELLO: {
            u64 minv = FIELD_GET(GENMASK(15, 0), msg);
            u64 maxv = FIELD_GET(GENMASK(31, 16), msg);
            u64 ver = maxv >= 12 ? 12 : maxv;
            if (ver < minv)
                ver = minv;
            pmp_send(RTKIT_EP_MGMT, FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO_ACK) | (ver << 16) | ver);
            break;
        }
        case MGMT_MSG_EPMAP: {
            u32 base = (u32)FIELD_GET(GENMASK(34, 32), msg);
            u32 bits = (u32)FIELD_GET(GENMASK(31, 0), msg);
            bool last = (msg & BIT(51)) != 0;
            if (base < 2)
                pmp_ep_bitmap |= ((u64)bits) << (base * 32);
            pmp_send(RTKIT_EP_MGMT, FIELD_PREP(MGMT_TYPE, MGMT_MSG_EPMAP) |
                                        FIELD_PREP(GENMASK(34, 32), base) |
                                        (last ? BIT(51) : BIT(0)));
            if (last) {
                static const u8 syseps[] = {
                    RTKIT_EP_CRASHLOG,      RTKIT_EP_SYSLOG, RTKIT_EP_DEBUG,    RTKIT_EP_IOREPORT,
                    RTKIT_EP_COREANALYTICS, RTKIT_EP_OSLOG,  RTKIT_EP_TRACEKIT,
                };
                for (unsigned int i = 0; i < ARRAY_SIZE(syseps); i++) {
                    if (pmp_ep_bitmap & BIT(syseps[i]))
                        pmp_send(RTKIT_EP_MGMT, FIELD_PREP(MGMT_TYPE, MGMT_MSG_START_EP) | BIT(1) |
                                                    FIELD_PREP(GENMASK(39, 32), syseps[i]));
                }
                /* The PMP takes its CoreAnalytics buffer, then acknowledges the IOP power
                 * state; AP_PWR_STATE follows that ACK. */
            }
            break;
        }
        case MGMT_MSG_IOP_PWR_STATE_ACK:
            pmp_iop_ready = true;
            pmp_send(RTKIT_EP_MGMT,
                     FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) | RTKIT_PWR_STATE_ON);
            break;
        case MGMT_MSG_AP_PWR_STATE:
            pmp_ap_ready = true;
            break;
        default:
            break;
    }
}

static void pmp_handle_msg(u32 ep, u64 msg)
{
    u64 type = FIELD_GET(MGMT_TYPE, msg);

    switch (ep) {
        case RTKIT_EP_MGMT:
            pmp_handle_mgmt(msg);
            return;

        case RTKIT_EP_COREANALYTICS: {
            u64 ca_type = FIELD_GET(CA_TYPE, msg);
            if (ca_type == CA_BUFFER_REQUEST) {
                u64 count = FIELD_GET(CA_COUNT, msg);
                u64 unit = (msg & CA_UNIT_4K) ? 0x1000ULL : ((msg & CA_UNIT_1M) ? 0x100000ULL : 0);
                if (!unit || !count || FIELD_GET(CA_IOVA, msg))
                    return;
                u64 dva = pmp_pool_alloc((u32)(count * unit), NULL);
                if (dva)
                    pmp_send(RTKIT_EP_COREANALYTICS,
                             FIELD_PREP(CA_TYPE, CA_BUFFER_REPLY) | FIELD_PREP(CA_COUNT, count) |
                                 FIELD_PREP(CA_IOVA, dva) |
                                 (unit == 0x1000ULL ? CA_UNIT_4K : CA_UNIT_1M));
            } else if (ca_type == CA_EVENT) {
                pmp_send(RTKIT_EP_COREANALYTICS,
                         FIELD_PREP(CA_TYPE, CA_EVENT_ACK) | (msg & CA_EVENT_ID));
            }
            return;
        }

        case RTKIT_EP_CRASHLOG:
            if (type == MSG_BUF_REQ && !pmp_service_active) {
                pmp_buffer_request(ep, msg);
            } else {
                if (!pmp_crashed)
                    PMP_LOG("HV: T8142 PMP: crashed (crashlog msg 0x%016lx)\n", msg);
                pmp_crashed = true;
            }
            return;

        case RTKIT_EP_SYSLOG:
            if (type == MSG_BUF_REQ) {
                pmp_buffer_request(ep, msg);
            } else if (type == SYSLOG_INIT) {
                pmp_syslog_entries = (u32)FIELD_GET(SYSLOG_N_ENTRIES, msg);
                pmp_syslog_msg_size = (u32)FIELD_GET(SYSLOG_MSG_SIZE, msg);
            } else if (type == SYSLOG_LOG) {
                pmp_syslog_line(msg);
                pmp_send(ep, msg); /* frees the slot */
            }
            return;

        case RTKIT_EP_IOREPORT:
            if (type == MSG_BUF_REQ)
                pmp_buffer_request(ep, msg);
            else if (type == 8ULL || type == 0xCULL)
                pmp_send(ep, msg); /* init/config ACKs */
            return;

        case RTKIT_EP_TRACEKIT:
        case RTKIT_EP_DEBUG:
            if (type == MSG_BUF_REQ)
                pmp_buffer_request(ep, msg);
            return;

        case RTKIT_EP_OSLOG: {
            u64 otype = FIELD_GET(GENMASK(63, 56), msg);
            /* Buffer request only; T8142 log notifications take no ACK (Linux rtkit.c). */
            if (otype == 1ULL && !FIELD_GET(GENMASK(35, 0), msg)) {
                u64 sz = FIELD_GET(GENMASK(55, 36), msg);
                u64 dva = sz ? pmp_pool_alloc((u32)sz, NULL) : 0;
                if (dva)
                    pmp_send(ep, FIELD_PREP(GENMASK(63, 56), 1ULL) |
                                     FIELD_PREP(GENMASK(55, 36), sz) |
                                     FIELD_PREP(GENMASK(35, 0), dva >> 12));
            }
            return;
        }

        case PMP_ENDPOINT:
            pmp_handle_ep20(msg);
            return;

        default:
            pmp_unk_count++;
            return;
    }
}

static void pmp_service(int budget)
{
    for (int i = 0; i < budget; i++) {
        u64 msg = 0;
        u32 ep = 0;
        if (!pmp_recv(&msg, &ep))
            break;
        pmp_poll_rx++;
        pmp_handle_msg(ep, msg);
    }
}

/* From the guest's WFI exit, off the big lock (hv_exc.c). */
void hv_pmp_t8142_idle_poll(void)
{
    if (!__atomic_load_n(&pmp_service_active, __ATOMIC_ACQUIRE))
        return;
    u64 now = hv_host_counter();
    if (now < __atomic_load_n(&pmp_next_idle_poll, __ATOMIC_RELAXED))
        return;
    if (__atomic_exchange_n(&pmp_busy, 1, __ATOMIC_ACQUIRE))
        return;
    if (now >= __atomic_load_n(&pmp_next_idle_poll, __ATOMIC_RELAXED)) {
        __atomic_store_n(&pmp_next_idle_poll, now + mrs(CNTFRQ_EL0) / 1000, __ATOMIC_RELAXED);
        pmp_quiet = true;
        pmp_service(16);
        pmp_quiet = false;
    }
    __atomic_store_n(&pmp_busy, 0, __ATOMIC_RELEASE);
}

void hv_pmp_t8142_poll(void)
{
    if (!pmp_service_active)
        return;
    if (!__atomic_exchange_n(&pmp_busy, 1, __ATOMIC_ACQUIRE)) {
        pmp_service(16);
        __atomic_store_n(&pmp_busy, 0, __ATOMIC_RELEASE);
    }
    /* Diagnostics only: a fault here is skipped and counted, never fatal. */
    if (pmp_report_pa && pmp_report_faults < 4) {
        enum exc_guard_t saved = exc_guard;
        int before = exc_count;
        exc_guard = GUARD_SKIP | GUARD_SILENT;
        u64 w = read64(pmp_report_pa);
        exc_guard = saved;
        if (exc_count == before) {
            pmp_report_word = w;
            pmp_report_reads++;
        } else {
            pmp_report_faults++;
        }
    }
}

bool hv_pmp_t8142_status_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_PMP_STATUS_CALL)
        return false;
    regs[0] = HV_WINDOWS_PMP_STATUS_ACK;
    regs[1] = (pmp_ready ? BIT(0) : 0) | (pmp_crashed ? BIT(1) : 0);
    regs[2] = pmp_ioreg_count;
    regs[3] = pmp_poll_rx;
    return true;
}

bool hv_pmp_t8142_diag_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_PMP_DIAG_CALL)
        return false;
    u64 chunk = regs[1];
    regs[0] = HV_WINDOWS_PMP_STATUS_ACK;
    regs[1] = (u64)(pmp_stage & 0xFFU) | ((u64)(pmp_ready ? 1U : 0U) << 8) |
              ((u64)(pmp_crashed ? 1U : 0U) << 9) | ((u64)(pmp_started_seen & 1U) << 10) |
              ((u64)(pmp_dart_bits & 0x1FU) << 11) | ((u64)(pmp_boot_rx & 0xFFFFU) << 16) |
              ((u64)(pmp_syslog_lines & 0xFFFFU) << 32) | ((u64)(pmp_unk_count & 0xFFFFU) << 48);
    regs[2] = 0;
    regs[3] = 0;
    if (chunk == 0xFF) {
        /* x2 = the report status word as EL2 last read it, x3 = [31:0] good reads, [47:32] faults,
         * [63:48] post-start messages */
        regs[2] = pmp_report_word;
        /* [47:32] faults (at most 4), [63:48] messages serviced after the start loop (low 16 bits)
         */
        regs[3] = (u64)pmp_report_reads | ((u64)(pmp_report_faults & 0xFFFFU) << 32) |
                  ((u64)(pmp_poll_rx & 0xFFFFU) << 48);
    } else if (chunk < sizeof(pmp_last_syslog) / 16) {
        memcpy(&regs[2], pmp_last_syslog + chunk * 16, 8);
        memcpy(&regs[3], pmp_last_syslog + chunk * 16 + 8, 8);
    }
    return true;
}

void hv_pmp_t8142_report(void)
{
    static u64 next;
    if (!pmp_service_active || (next && !timeout_expired(next)))
        return;
    next = timeout_calculate(60 * 1000000);
    printf("HV: T8142 PMP: %s rx=%u ioregs=%u (adt %u, missing %u) unk=%u sendfail=%u pool=%lu KiB "
           "crashed=%d ctrl=0x%x\n",
           pmp_ready ? "running" : "start failed, mailbox serviced", pmp_poll_rx, pmp_ioreg_count,
           pmp_ioreg_hits, pmp_ioreg_misses, pmp_unk_count, pmp_send_fail, pmp_pool_off >> 10,
           pmp_crashed, read32(pmp_asc_cpu + ASC_CPU_CONTROL));
}

static bool pmp_patch_bootargs(void)
{
    u32 off = read32(pmp_sram_base + PMP_BOOTARGS_OFF);
    u32 sz = read32(pmp_sram_base + PMP_BOOTARGS_SIZE);
    if (!sz || off > pmp_sram_size || sz > pmp_sram_size - off || sz > 4096) {
        printf("HV: T8142 PMP: invalid bootargs header off=0x%x sz=0x%x\n", off, sz);
        return false;
    }

    u8 buf[4096];
    for (u32 i = 0; i < sz; i++)
        buf[i] = read8(pmp_sram_base + off + i);

    u32 dvid = 0, pmc = 0, pmc_pmgr = 0;
    int chosen = adt_path_offset(adt, "/chosen");
    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    if (chosen < 0 || pmgr < 0 || ADT_GETPROP(adt, chosen, "dram-vendor-id", &dvid) < 0) {
        printf("HV: T8142 PMP: no dram-vendor-id in /chosen\n");
        return false;
    }
    bool has_pmc = ADT_GETPROP(adt, pmgr, "pmc", &pmc) >= 0;
    bool has_pmc_pmgr = ADT_GETPROP(adt, pmgr, "pmc-pmgr", &pmc_pmgr) >= 0;

    struct {
        u32 key;
        u32 val;
        bool present;
    } patches[] = {
        {0x42444944U, (u32)board_id, true},                /* BDID */
        {0x44564944U, dvid, true},                         /* DVID */
        {0x504D435FU, pmc, has_pmc},                       /* PMC_ */
        {0x504D4356U, pmc_pmgr & 1U, has_pmc_pmgr},        /* PMCV */
        {0x504D4342U, (pmc_pmgr >> 3) & 1U, has_pmc_pmgr}, /* PMCB */
    };

    /* Validate the whole record list before writing anything. */
    u32 pos = 0;
    while (pos < sz) {
        if (sz - pos < 8)
            return false;
        u32 key, rlen;
        memcpy(&key, buf + pos, 4);
        memcpy(&rlen, buf + pos + 4, 4);
        if (rlen > sz - pos - 8)
            return false;
        for (unsigned int p = 0; p < ARRAY_SIZE(patches); p++) {
            if (patches[p].key == key && (rlen < 1 || rlen > 8))
                return false;
        }
        pos += 8 + rlen;
    }

    u32 patched = 0;
    pos = 0;
    while (pos < sz) {
        u32 key, rlen;
        memcpy(&key, buf + pos, 4);
        memcpy(&rlen, buf + pos + 4, 4);
        for (unsigned int p = 0; p < ARRAY_SIZE(patches); p++) {
            if (patches[p].present && patches[p].key == key) {
                u64 v64 = patches[p].val;
                memcpy(buf + pos + 8, &v64, rlen);
                patched |= BIT(p);
            }
        }
        pos += 8 + rlen;
    }

    for (u32 i = 0; i < sz; i++)
        write8(pmp_sram_base + off + i, buf[i]);
    sysop("dsb sy");
    printf("HV: T8142 PMP: bootargs at +0x%x/0x%x patched (mask 0x%x): BDID 0x%x DVID 0x%x PMC_ %u "
           "pmc-pmgr 0x%x\n",
           off, sz, patched, board_id, dvid, pmc, pmc_pmgr);
    return true;
}

static bool pmp_power(const char *path)
{
    int node = adt_path_offset(adt, path);
    u32 length = 0;
    const void *gates = node >= 0 ? adt_getprop(adt, node, "clock-gates", &length) : NULL;
    return node >= 0 &&
           (!gates || !length ||
            (!(length % 4) && pmgr_adt_power_enable(path) >= 0 && pmgr_adt_is_powered(path) == 1));
}

/* The SRAM is the pmp reg the nub's region-base/region-size names. */
static bool pmp_find_sram(u64 *base, u64 *size, bool verbose)
{
    int path[8];
    int nub = adt_path_offset(adt, PMP_NUB_PATH);
    u64 rbase = 0, rsize = 0;
    if (nub < 0 || adt_path_offset_trace(adt, PMP_PATH, path) < 0 ||
        ADT_GETPROP(adt, nub, "region-base", &rbase) < 0 ||
        ADT_GETPROP(adt, nub, "region-size", &rsize) < 0 || !rsize) {
        if (verbose)
            printf("HV: T8142 PMP: iop-pmp-nub has no 64-bit region-base/region-size\n");
        return false;
    }
    for (int i = 0; i < 8; i++) {
        u64 b, s;
        if (adt_get_reg(adt, path, "reg", i, &b, &s) < 0)
            break;
        if (b == rbase && s == rsize) {
            *base = b;
            *size = s;
            return true;
        }
    }
    if (verbose)
        printf("HV: T8142 PMP: no pmp reg matches region-base 0x%lx/0x%lx\n", rbase, rsize);
    return false;
}

bool hv_pmp_t8142_sram(u64 *base, u64 *size)
{
    return chip_id == T8142 && pmp_find_sram(base, size, false);
}

/* The report page (see PMP_REPORT_PATH). Diagnostics only: a miss leaves pmp_report_pa 0. */
static void pmp_find_report(void)
{
    int path[8];
    u64 base = 0, size = 0;
    if (adt_path_offset_trace(adt, PMP_REPORT_PATH, path) < 0 ||
        adt_get_reg(adt, path, "reg", PMP_REPORT_REG, &base, &size) < 0 ||
        size != PMP_REPORT_REG_SIZE || (base & (SZ_16K - 1))) {
        printf("HV: T8142 PMP: %s reg[%d] is not the report page; status word not read\n",
               PMP_REPORT_PATH, PMP_REPORT_REG);
        return;
    }
    pmp_report_pa = base + PMP_REPORT_STATUS_OFF;
}

static bool pmp_resources(u32 *sid, u64 *vm_base)
{
    int pmp = adt_path_offset(adt, PMP_PATH);
    int dart = adt_path_offset(adt, PMP_DART_PATH);
    int mapper = adt_path_offset(adt, PMP_MAPPER);
    pmp_nub_node = adt_path_offset(adt, PMP_NUB_PATH);
    if (pmp < 0 || dart < 0 || mapper < 0 || pmp_nub_node < 0 ||
        !adt_is_compatible(adt, pmp, "iop,ascwrap-v6") ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        !adt_is_compatible(adt, mapper, "iommu-mapper")) {
        printf("HV: T8142 PMP: ADT nodes missing or of an unexpected type\n");
        return false;
    }
    u32 parent = 0, phandle = 0;
    if (ADT_GETPROP(adt, pmp, "iommu-parent", &parent) < 0 ||
        ADT_GETPROP(adt, mapper, "AAPL,phandle", &phandle) < 0 || parent != phandle ||
        ADT_GETPROP(adt, mapper, "reg", sid) < 0 || *sid >= 16) {
        printf("HV: T8142 PMP: iommu-parent does not name dart-pmp's mapper\n");
        return false;
    }
    if (ADT_GETPROP(adt, dart, "vm-base", vm_base) < 0 || !*vm_base || (*vm_base & (SZ_16K - 1)) ||
        *vm_base > GENMASK(41, 0) - PMP_POOL_SZ) {
        printf("HV: T8142 PMP: dart-pmp vm-base unusable\n");
        return false;
    }
    if (!pmp_find_sram(&pmp_sram_base, &pmp_sram_size, true))
        return false;
    if (pmp_sram_size < PMP_BOOTARGS_SIZE + 4) {
        printf("HV: T8142 PMP: SRAM 0x%lx/0x%lx too small for the boot arguments\n", pmp_sram_base,
               pmp_sram_size);
        return false;
    }
    return true;
}

/*
 * The pool the PMP reads and writes becomes Normal-NC in every alias of EL2's map.
 * mmu_add_mapping() only invalidates EL1&0 translations, and this runs after hv_init() (E2H=1,
 * TGE=0): EL2's own entries are invalidated here, and every page is then checked to translate as
 * Normal-NC (prepare_area() in hv_mtp_t8152.c does the same for the MTP's rings).
 */
#define PMP_ATTR_NORMAL_NC     0x44
#define PMP_ATTR_NORMAL_NC_XS0 0x40 /* the same memory type as FEAT_XS reports it */

static bool pmp_pool_uncached(void)
{
    u64 pool = (u64)pmp_pool;
    dc_civac_range(pmp_pool, PMP_POOL_SZ);
    sysop("dsb sy");
    mmu_add_mapping(pool, pool, PMP_POOL_SZ, MAIR_IDX_NORMAL_NC, PERM_RW);
    mmu_add_mapping(pool | REGION_RWX_EL0, pool, PMP_POOL_SZ, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
    mmu_add_mapping(pool | REGION_RW_EL0, pool, PMP_POOL_SZ, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
    mmu_add_mapping(pool | REGION_RX_EL1, pool, PMP_POOL_SZ, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
    mmu_flush_own_tlb();
    for (u64 off = 0; off < PMP_POOL_SZ; off += SZ_16K) {
        int attr = mmu_probe_attr(pool + off);
        if (attr != PMP_ATTR_NORMAL_NC && attr != PMP_ATTR_NORMAL_NC_XS0) {
            printf("HV: T8142 PMP: pool page 0x%lx translates with attribute %d, not Normal-NC\n",
                   pool + off, attr);
            return false;
        }
    }
    /* Lines a speculative fill brought in through the old cacheable translation go too. */
    dc_civac_range(pmp_pool, PMP_POOL_SZ);
    sysop("dsb sy");
    memset(pmp_pool, 0, PMP_POOL_SZ);
    sysop("dsb sy");
    return true;
}

int hv_pmp_t8142_prepare(void)
{
    if (chip_id != T8142)
        return 0;
    if (pmp_prepared)
        return pmp_ready ? 0 : -1;
    pmp_prepared = true;
    pmp_stage = PMP_STAGE_RESOURCES;

    u32 sid = 0;
    u64 vm_base = 0;
    if (!pmp_resources(&sid, &vm_base))
        return -1;
    pmp_find_report();
    pmp_stage = PMP_STAGE_POWER;

    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    bool ok = dapf_init(PMP_DART_PATH, 1) >= 0 && pmp_power(PMP_DART_PATH) && pmp_power(PMP_PATH);
    exc_guard = saved;
    if (!ok || exc_count != before) {
        printf("HV: T8142 PMP: DAPF or power-up failed (exc %d)\n", exc_count - before);
        return -1;
    }
    pmp_stage = PMP_STAGE_ASC;

    pmp_asc = asc_init(PMP_PATH);
    int apath[8];
    if (!pmp_asc || adt_path_offset_trace(adt, PMP_PATH, apath) < 0 ||
        adt_get_reg(adt, apath, "reg", 0, &pmp_asc_cpu, NULL) < 0)
        return -1;
    pmp_stage = PMP_STAGE_CPU_BUSY;
    u32 ctrl = read32(pmp_asc_cpu + ASC_CPU_CONTROL);
    if (asc_cpu_running(pmp_asc)) {
        /* Not iBoot's state on this Mac; a session that is not ours cannot be serviced. */
        printf("HV: T8142 PMP: ASC CPU already running (ctrl 0x%x); leaving it alone\n", ctrl);
        return -1;
    }

    pmp_stage = PMP_STAGE_BOOTARGS;
    if (!pmp_patch_bootargs())
        return -1;
    pmp_stage = PMP_STAGE_MEMORY;

    pmp_ioreg_lens = calloc(PMP_MAX_IOREGS, sizeof(u32));
    pmp_pool = memalign(SZ_16K, PMP_POOL_SZ);
    if (!pmp_ioreg_lens || !pmp_pool) {
        printf("HV: T8142 PMP: out of EL2 memory\n");
        return -1;
    }
    if (!pmp_pool_uncached())
        return -1;

    pmp_stage = PMP_STAGE_DART;
    if (dart_adt_locked(PMP_DART_PATH, 0)) {
        /* iBoot locks dart-pmp's TTBR/TCR on this Mac (PROTECT 0xe7, as Linux reports). The
         * tables are RAM: map the pool into the inherited roots, as Linux's DART driver does. */
        pmp_dart_bits |= PMP_DART_LOCKED;
        pmp_dart = dart_init_adt_display(PMP_DART_PATH, 0, (int)sid);
        if (!pmp_dart) {
            pmp_dart_bits |= PMP_DART_INIT_FAIL;
            printf("HV: T8142 PMP: locked dart-pmp SID %u has no translating inherited root\n",
                   sid);
            return -1;
        }
    } else {
        pmp_dart = dart_init_adt(PMP_DART_PATH, 0, (int)sid, false);
        if (!pmp_dart || dart_is_locked(pmp_dart)) {
            pmp_dart_bits |= PMP_DART_INIT_FAIL;
            printf("HV: T8142 PMP: dart-pmp SID %u could not be set up\n", sid);
            return -1;
        }
        if (dart_t8110_use_three_tables(pmp_dart) < 0) {
            pmp_dart_bits |= PMP_DART_3T_FAIL;
            printf("HV: T8142 PMP: dart-pmp SID %u could not switch to three tables\n", sid);
            return -1;
        }
    }
    pmp_dva_base = vm_base;
    pmp_stage = PMP_STAGE_POOL_MAP;
    /* The bits the stream's tables walk: 42, or 36 in an inherited two-table stream (J815), where
     * the ones above are a tag. The pool must not run over their end. */
    u64 walked = dart_iova_mask(pmp_dart);
    if ((pmp_dva_base & walked) > walked + 1 - PMP_POOL_SZ) {
        pmp_dart_bits |= PMP_DART_MAP_FAIL;
        printf("HV: T8142 PMP: pool at DVA 0x%lx runs over the stream's 0x%lx\n", pmp_dva_base,
               walked);
        return -1;
    }
    if (dart_map(pmp_dart, pmp_dva_base, pmp_pool, PMP_POOL_SZ) < 0 ||
        dart_translate_silent(pmp_dart, pmp_dva_base) != (void *)pmp_pool ||
        dart_translate_silent(pmp_dart, pmp_dva_base + PMP_POOL_SZ - SZ_16K) !=
            (void *)(pmp_pool + PMP_POOL_SZ - SZ_16K)) {
        pmp_dart_bits |= PMP_DART_MAP_FAIL;
        printf("HV: T8142 PMP: pool map at DVA 0x%lx failed\n", pmp_dva_base);
        return -1;
    }
    printf("HV: T8142 PMP: SRAM 0x%lx/0x%lx, SID %u %s-table%s, pool %p at DVA 0x%lx\n",
           pmp_sram_base, pmp_sram_size, sid, walked > GENMASK(35, 0) ? "three" : "two",
           (pmp_dart_bits & PMP_DART_LOCKED) ? " (locked)" : "", pmp_pool, pmp_dva_base);

    pmp_stage = PMP_STAGE_RTKIT;
    /* Release the CPU, wake RTKit (IOP power INIT), and run the polled v12 boot. */
    asc_cpu_start(pmp_asc);
    sysop("dsb sy");
    pmp_send(RTKIT_EP_MGMT, FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) | RTKIT_PWR_STATE_INIT);

    u64 deadline = timeout_calculate(3000000);
    bool ep20_started = false;
    u64 ep20_idle_until = 0;
    u32 rx_cnt = 0, ep20_rx = 0;
    u32 rx_eps[16];
    u64 rx_msgs[16];

    while (!timeout_expired(deadline)) {
        u64 msg = 0;
        u32 ep = 0;
        if (pmp_recv(&msg, &ep)) {
            if (rx_cnt < 16) {
                rx_eps[rx_cnt] = ep;
                rx_msgs[rx_cnt] = msg;
            }
            rx_cnt++;
            if (ep20_started && ep == PMP_ENDPOINT)
                ep20_rx++;
            pmp_handle_msg(ep, msg);
            if (pmp_iop_ready && pmp_ap_ready && !ep20_started) {
                if (!(pmp_ep_bitmap & BIT(PMP_ENDPOINT)) ||
                    !pmp_send(RTKIT_EP_MGMT, FIELD_PREP(MGMT_TYPE, MGMT_MSG_START_EP) | BIT(1) |
                                                 FIELD_PREP(GENMASK(39, 32), PMP_ENDPOINT)))
                    break;
                ep20_started = true;
                ep20_idle_until = timeout_calculate(250000);
            } else if (ep20_started && ep == PMP_ENDPOINT &&
                       ((msg >> PMP_OPC_SHIFT) & 0xFFULL) != PMP_OPC_UPDATE_IOREG) {
                ep20_idle_until = timeout_calculate(120000);
            }
        } else {
            /* Linux sees "PMP started" ~0.7 s after the endpoint is ready: keep answering until
             * then (the 3 s deadline still bounds it), so the PMP is up before Windows runs. */
            if (ep20_started && timeout_expired(ep20_idle_until) && pmp_started_seen)
                break;
            udelay(50);
        }
    }

    pmp_boot_rx = rx_cnt;
    /* A start request says nothing yet: the endpoint has to have answered it. */
    if (!ep20_started || (!ep20_rx && !pmp_started_seen) || pmp_crashed) {
        printf("HV: T8142 PMP: RTKit boot failed (rx=%u ep20=%d/%u iop=%d ap=%d epbm=0x%lx "
               "crashed=%d ctrl=0x%x sts=0x%x)\n",
               rx_cnt, ep20_started, ep20_rx, pmp_iop_ready, pmp_ap_ready, pmp_ep_bitmap,
               pmp_crashed, read32(pmp_asc_cpu + ASC_CPU_CONTROL),
               read32(pmp_asc_cpu + ASC_CPU_STATUS));
        for (u32 i = 0; i < rx_cnt && i < 16; i++)
            printf("HV: T8142 PMP:   rx[%u] ep=0x%02x msg=0x%016lx\n", i, rx_eps[i], rx_msgs[i]);
        /*
         * Keep servicing a CPU that runs: a full mailbox would stall it either way. It is still
         * not a running PMP (pmp_ready stays false), so the guest is told there is none.
         */
        bool serviced = asc_cpu_running(pmp_asc) && !pmp_crashed;
        __atomic_store_n(&pmp_service_active, serviced, __ATOMIC_RELEASE);
        if (serviced)
            printf("HV: T8142 PMP: ASC CPU still runs: mailbox serviced, PMP reported absent\n");
        return -1;
    }

    pmp_ready = true;
    __atomic_store_n(&pmp_service_active, true, __ATOMIC_RELEASE);
    pmp_stage = PMP_STAGE_RUNNING;
    printf("HV: T8142 PMP: running (rx=%u, %u ioregs / %u from the ADT / %u missing, epbm=0x%lx, "
           "pool %lu KiB, ctrl=0x%x)\n",
           rx_cnt, pmp_ioreg_count, pmp_ioreg_hits, pmp_ioreg_misses, pmp_ep_bitmap,
           pmp_pool_off >> 10, read32(pmp_asc_cpu + ASC_CPU_CONTROL));
    return 0;
}
