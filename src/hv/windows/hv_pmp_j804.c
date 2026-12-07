/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) EL2 PMP bring-up.
 *
 * Steps:
 *   1. Verify PMP PMGR power state (0x300701540) is active; if ASC+0x44 bit 4
 *      is already set, report running and return.
 *   2. Validate & patch PMP SRAM (0x300500000) boot-argument TLV table
 *      (offset +0x22C, size +0x230): BDID, DVID, PMC_, PMCV, PMCB.
 *   3. Adopt dart-sbr (0x318100000) stream 6 (handling both TCR=1 3-level
 *      and TCR=9 4-level walks) and map a 4 MiB Normal-NC pool at DVA
 *      0x118_0000_0000, followed by Gen3 TLBI on SID 6.
 *   4. Set ASC+0x44 |= BIT(4), complete polled RTKit v12 handshake on
 *      post-office mailbox #0 (0x316020000, split 64-bit) including EP 7
 *      (CoreAnalytics), and start EP 0x20.
 *   5. Service EP 0x20 (GET_IOVA_TABLE, MALLOC, FREE, SET_BUF,
 *      REGISTER_IOREG reading directly from live ADT /arm-io/pmp/iop-pmp-nub,
 *      SET_IOREG, UPDATE_IOREG) during bring-up and periodically in hv_tick.
 */

#include "hv_pmp_j804.h"
#include "adt.h"
#include "cpu_regs.h"
#include "dart.h"
#include "exception.h"
#include "hv_t8152.h"
#include "malloc.h"
#include "memory.h"
#include "mtp_bringup.h"
#include "mtp_dart_t8152.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define J804_BOARD_ID 0x22

#define J804_PMP_PMGR_PS   0x300701540UL
#define J804_PMP_SRAM_BASE 0x300500000UL
#define J804_PMP_SRAM_SIZE 0xD0000UL
#define J804_PMP_ASC_BASE  0x300E00000UL
#define J804_PMP_MBOX_BASE 0x316020000UL /* post-office window 0 */
#define J804_SBR_DART_BASE    0x318100000UL
#define J804_SBR_DART_TLBI_AP 0x200000780UL
#define J804_SBR_DART_ROUTE   0x4604UL

#define J804_PMP_SID      6U
#define J804_PMP_DVA_BASE 0x11800000000ULL
#define J804_PMP_POOL_SZ  (8UL << 20) /* 8 MiB (512 16-KiB pages in 1 L3 table) */

#define PMP_BOOTARGS_OFF  0x22CUL
#define PMP_BOOTARGS_SIZE 0x230UL

#define PMP_MBOX_RECV0 0x00UL
#define PMP_MBOX_RECV1 0x08UL
#define PMP_MBOX_SEND0 0x10UL
#define PMP_MBOX_SEND1 0x18UL
#define PMP_MBOX_CTRL  0x20UL

#define RTKIT_EP_MGMT          0U
#define RTKIT_EP_CRASHLOG      1U
#define RTKIT_EP_SYSLOG        2U
#define RTKIT_EP_DEBUG         3U
#define RTKIT_EP_IOREPORT      4U
#define RTKIT_EP_COREANALYTICS 7U
#define RTKIT_EP_OSLOG         8U
#define PMP_ENDPOINT           0x20U

#define MGMT_TYPE                  GENMASK(59, 52)
#define MGMT_PWR_STATE             GENMASK(15, 0)
#define MGMT_MSG_HELLO             1ULL
#define MGMT_MSG_HELLO_ACK         2ULL
#define MGMT_MSG_START_EP          5ULL
#define MGMT_MSG_IOP_PWR_STATE     6ULL
#define MGMT_MSG_IOP_PWR_STATE_ACK 7ULL
#define MGMT_MSG_EPMAP             8ULL
#define MGMT_MSG_AP_PWR_STATE      0xBULL

#define MSG_BUF_REQ      1ULL
#define MSG_BUF_REQ_SIZE GENMASK(51, 44)
#define MSG_BUF_REQ_IOVA GENMASK(41, 0)

/* CoreAnalytics (EP 7) wire format from Linux drivers/soc/apple/rtkit.c */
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

#define PMP_MAX_ALLOCS 256
#define PMP_MAX_IOREGS 2048

struct pmp_alloc_entry {
    u64 dva;
    u64 pa;
    u32 size;
    u32 cap;
    bool active;
};

static bool pmp_prepared;
static bool pmp_ready;
static u8 *pmp_pool;
static u64 pmp_pool_off;
static u64 pmp_value_buf_dva;
static int pmp_nub_node = -1;
static struct pmp_alloc_entry pmp_allocs[PMP_MAX_ALLOCS];
static u32 *pmp_ioreg_lens;
static u32 pmp_ioreg_count;
static u32 pmp_ioreg_hits;
static u32 pmp_poll_rx;
static u32 pmp_unk_count;
static u64 pmp_ep_bitmap;
static bool pmp_iop_ready;
static bool pmp_ap_ready;

bool hv_pmp_j804_running(void)
{
    return pmp_ready;
}

void hv_pmp_j804_debug_stats(u32 *out_ioregs, u32 *out_hits, u32 *out_poll_rx, u32 *out_unk)
{
    if (out_ioregs)
        *out_ioregs = pmp_ioreg_count;
    if (out_hits)
        *out_hits = pmp_ioreg_hits;
    if (out_poll_rx)
        *out_poll_rx = pmp_poll_rx;
    if (out_unk)
        *out_unk = pmp_unk_count;
}

static bool pmp_mbox_can_recv(void)
{
    return (read32(J804_PMP_MBOX_BASE + PMP_MBOX_CTRL) & 0xFU) != 0;
}

static bool pmp_mbox_can_send(void)
{
    return ((read32(J804_PMP_MBOX_BASE + PMP_MBOX_CTRL) >> 8) & 0xFU) != 0;
}

static bool pmp_mbox_recv(u64 *msg0, u32 *ep)
{
    if (!pmp_mbox_can_recv())
        return false;
    u64 lo = 0, hi = 0;
    /* T8152 post-office mailboxes require paired 128-bit LDP/STP accesses. */
    asm volatile("ldp %0, %1, [%2]"
                 : "=r"(lo), "=r"(hi)
                 : "r"(J804_PMP_MBOX_BASE + PMP_MBOX_RECV0)
                 : "memory");
    *msg0 = lo;
    *ep = (u32)(hi & 0xFFU);
    return true;
}

static bool pmp_mbox_send(u32 ep, u64 msg0)
{
    u64 deadline = timeout_calculate(pmp_ready ? 2000 : 500000);
    while (!pmp_mbox_can_send()) {
        if (timeout_expired(deadline))
            return false;
        udelay(10);
    }
    u64 hi = (u64)ep;
    asm volatile("stp %0, %1, [%2]"
                 :
                 : "r"(msg0), "r"(hi), "r"(J804_PMP_MBOX_BASE + PMP_MBOX_SEND0)
                 : "memory");
    return true;
}

static u64 pmp_pool_alloc(u32 size, u64 *out_pa)
{
    u32 aligned = ALIGN_UP(size ? size : 16U, SZ_16K);
    if (!pmp_pool || pmp_pool_off + aligned > J804_PMP_POOL_SZ)
        return 0;
    u64 off = pmp_pool_off;
    pmp_pool_off += aligned;
    memset(pmp_pool + off, 0, aligned);
    sysop("dsb sy");
    if (out_pa)
        *out_pa = (u64)(pmp_pool + off);
    return J804_PMP_DVA_BASE + off;
}

static struct pmp_alloc_entry *pmp_find_alloc(u64 dva)
{
    for (int i = PMP_MAX_ALLOCS - 1; i >= 0; i--) {
        if (pmp_allocs[i].active && pmp_allocs[i].dva == dva)
            return &pmp_allocs[i];
    }
    return NULL;
}

static void pmp_handle_ep20(u64 msg)
{
    u64 opc = (msg >> PMP_OPC_SHIFT) & 0xFFULL;
    u64 reply = 0;

    switch (opc) {
        case PMP_OPC_GET_IOVA_TABLE:
            /* No apple,pio-ranges on J804 PMP: return bare ACK. */
            reply = (PMP_OPC_GET_IOVA_TABLE | PMP_OPC_ACK) << PMP_OPC_SHIFT;
            break;

        case PMP_OPC_MALLOC: {
            u32 sz = (u32)(msg & 0xFFFFFFULL);
            u32 aligned = ALIGN_UP(sz ? sz : 16U, SZ_16K);
            u64 dva = 0;
            /* First reuse the smallest freed slot that fits (avoids pool exhaustion). */
            int best = -1;
            int empty = -1;
            for (int i = 0; i < PMP_MAX_ALLOCS; i++) {
                if (!pmp_allocs[i].active) {
                    if (pmp_allocs[i].cap >= aligned) {
                        if (best < 0 || pmp_allocs[i].cap < pmp_allocs[best].cap)
                            best = i;
                    } else if (pmp_allocs[i].cap == 0 && empty < 0) {
                        empty = i;
                    }
                }
            }
            if (best >= 0) {
                dva = pmp_allocs[best].dva;
                pmp_allocs[best].size = sz;
                pmp_allocs[best].active = true;
                memset((void *)pmp_allocs[best].pa, 0, aligned);
                sysop("dsb sy");
            } else {
                u64 pa = 0;
                dva = pmp_pool_alloc(sz, &pa);
                if (!dva) {
                    printf("HV: T8152 PMP: pool exhausted on MALLOC(%u)\n", sz);
                    return;
                }
                int slot = empty;
                if (slot < 0) {
                    for (int i = 0; i < PMP_MAX_ALLOCS; i++) {
                        if (!pmp_allocs[i].active) {
                            slot = i;
                            break;
                        }
                    }
                }
                if (slot >= 0)
                    pmp_allocs[slot] = (struct pmp_alloc_entry){dva, pa, sz, aligned, true};
            }
            reply = ((PMP_OPC_MALLOC | PMP_OPC_ACK) << PMP_OPC_SHIFT) | (dva & 0xFFFFFFFFFFFFULL);
            break;
        }

        case PMP_OPC_FREE: {
            u64 dva = msg & 0xFFFFFFFFFFFFULL;
            struct pmp_alloc_entry *e = pmp_find_alloc(dva);
            if (e)
                e->active = false;
            reply = (PMP_OPC_FREE | PMP_OPC_ACK) << PMP_OPC_SHIFT;
            break;
        }

        case PMP_OPC_SET_BUF: {
            u64 dva = msg & 0xFFFFFFFFFFFFULL;
            struct pmp_alloc_entry *e = pmp_find_alloc(dva);
            if (!e || e->size < 8)
                return;
            pmp_value_buf_dva = *(volatile u64 *)e->pa;
            reply = (PMP_OPC_SET_BUF | PMP_OPC_ACK) << PMP_OPC_SHIFT;
            break;
        }

        case PMP_OPC_REGISTER_IOREG: {
            u64 dva = msg & 0xFFFFFFFFFFFFULL;
            struct pmp_alloc_entry *mb = pmp_find_alloc(dva);
            if (!mb || mb->size < 0x44)
                return;
            u32 sz = *(volatile u32 *)(mb->pa + 0x40);
            if (sz == 0 && pmp_nub_node >= 0 && pmp_value_buf_dva) {
                char name[0x31];
                memcpy(name, (const void *)mb->pa, 0x30);
                name[0x30] = '\0';
                struct pmp_alloc_entry *vb = pmp_find_alloc(pmp_value_buf_dva);
                if (vb) {
                    u32 prop_len = 0;
                    const void *prop = adt_getprop(adt, pmp_nub_node, name, &prop_len);
                    if (prop && prop_len > 0 && prop_len <= vb->size) {
                        memcpy((void *)vb->pa, prop, prop_len);
                        sysop("dsb sy");
                        sz = prop_len;
                        pmp_ioreg_hits++;
                    }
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
            reply = PMP_OPC_CONFIRM_IOREG << PMP_OPC_SHIFT;
            break;

        default:
            pmp_unk_count++;
            return;
    }

    pmp_mbox_send(PMP_ENDPOINT, reply);
}

static void pmp_handle_msg(u32 ep, u64 msg)
{
    u64 type = FIELD_GET(MGMT_TYPE, msg);

    if (ep == RTKIT_EP_MGMT) {
        switch (type) {
            case MGMT_MSG_HELLO: {
                u64 minv = FIELD_GET(GENMASK(15, 0), msg);
                u64 maxv = FIELD_GET(GENMASK(31, 16), msg);
                u64 ver = maxv >= 12 ? 12 : (maxv >= minv ? maxv : 12);
                u64 ack = FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO_ACK) | (ver << 16) | ver;
                pmp_mbox_send(RTKIT_EP_MGMT, ack);
                break;
            }
            case MGMT_MSG_EPMAP: {
                u32 base = (u32)FIELD_GET(GENMASK(34, 32), msg);
                u32 bits = (u32)FIELD_GET(GENMASK(31, 0), msg);
                bool done = (msg & BIT(51)) != 0;
                if (base < 2)
                    pmp_ep_bitmap |= ((u64)bits) << (base * 32);
                u64 reply = FIELD_PREP(MGMT_TYPE, MGMT_MSG_EPMAP) |
                            FIELD_PREP(GENMASK(34, 32), base) | (done ? BIT(51) : BIT(0));
                pmp_mbox_send(RTKIT_EP_MGMT, reply);
                if (done) {
                    static const u8 syseps[] = {
                        RTKIT_EP_CRASHLOG, RTKIT_EP_SYSLOG,        RTKIT_EP_DEBUG,
                        RTKIT_EP_IOREPORT, RTKIT_EP_COREANALYTICS, RTKIT_EP_OSLOG,
                    };
                    for (unsigned int i = 0; i < ARRAY_SIZE(syseps); i++) {
                        if (pmp_ep_bitmap & BIT(syseps[i])) {
                            u64 start = FIELD_PREP(MGMT_TYPE, MGMT_MSG_START_EP) | BIT(1) |
                                        FIELD_PREP(GENMASK(39, 32), syseps[i]);
                            pmp_mbox_send(RTKIT_EP_MGMT, start);
                        }
                    }
                    /* Do NOT send AP_PWR_STATE yet: PMP waits for CoreAnalytics (EP 7) buffer
                     * setup, then sends IOP_PWR_STATE_ACK(0x20), after which we send AP_PWR_STATE(0x20). */
                }
                break;
            }
            case MGMT_MSG_IOP_PWR_STATE_ACK:
                pmp_iop_ready = true;
                pmp_mbox_send(RTKIT_EP_MGMT,
                              FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) | 0x20ULL);
                break;
            case MGMT_MSG_AP_PWR_STATE:
                pmp_ap_ready = true;
                break;
            default:
                break;
        }
        return;
    }

    if (ep == RTKIT_EP_COREANALYTICS) {
        u64 ca_type = FIELD_GET(CA_TYPE, msg);
        if (ca_type == CA_BUFFER_REQUEST) {
            u64 count = FIELD_GET(CA_COUNT, msg);
            u64 unit = (msg & CA_UNIT_4K) ? 0x1000ULL : ((msg & CA_UNIT_1M) ? 0x100000ULL : 0ULL);
            u64 iova = FIELD_GET(CA_IOVA, msg);
            if (unit && count && !iova) {
                u64 bytes = count * unit;
                u64 dva = pmp_pool_alloc((u32)bytes, NULL);
                if (dva) {
                    u64 reply = FIELD_PREP(CA_TYPE, CA_BUFFER_REPLY) |
                                FIELD_PREP(CA_COUNT, count) | FIELD_PREP(CA_IOVA, dva) |
                                (unit == 0x1000ULL ? CA_UNIT_4K : CA_UNIT_1M);
                    pmp_mbox_send(RTKIT_EP_COREANALYTICS, reply);
                }
            }
        } else if (ca_type == CA_EVENT) {
            u64 reply = FIELD_PREP(CA_TYPE, CA_EVENT_ACK) | (msg & CA_EVENT_ID);
            pmp_mbox_send(RTKIT_EP_COREANALYTICS, reply);
        }
        return;
    }

    if (ep == RTKIT_EP_CRASHLOG || ep == RTKIT_EP_SYSLOG || ep == RTKIT_EP_IOREPORT) {
        if (type == MSG_BUF_REQ) {
            u64 n4k = FIELD_GET(MSG_BUF_REQ_SIZE, msg);
            u64 iova = FIELD_GET(MSG_BUF_REQ_IOVA, msg);
            /* Always allocate & reply when iova==0, or if firmware gave a preset outside SRAM. */
            if (!iova || iova < J804_PMP_SRAM_BASE ||
                iova >= J804_PMP_SRAM_BASE + J804_PMP_SRAM_SIZE) {
                u64 dva = pmp_pool_alloc((u32)((n4k ? n4k : 4ULL) * 4096ULL), NULL);
                if (dva) {
                    u64 reply = FIELD_PREP(MGMT_TYPE, MSG_BUF_REQ) |
                                FIELD_PREP(MSG_BUF_REQ_SIZE, n4k) |
                                FIELD_PREP(MSG_BUF_REQ_IOVA, dva);
                    pmp_mbox_send(ep, reply);
                }
            }
        } else if (ep == RTKIT_EP_SYSLOG && type == 5ULL) {
            /* Echo syslog index ACK so firmware frees the slot. */
            pmp_mbox_send(ep, msg);
        } else if (ep == RTKIT_EP_IOREPORT && (type == 8ULL || type == 0xCULL)) {
            /* Echo IOReport init/config ACKs (required by RTKit v12). */
            pmp_mbox_send(ep, msg);
        }
        return;
    }

    if (ep == RTKIT_EP_OSLOG) {
        u64 otype = FIELD_GET(GENMASK(63, 56), msg);
        if (type == 0x10ULL && otype == 1ULL) {
            u64 sz = FIELD_GET(GENMASK(55, 36), msg);
            u64 dva = pmp_pool_alloc((u32)(sz ? sz : 0x4000), NULL);
            if (dva) {
                u64 reply = FIELD_PREP(MGMT_TYPE, 0x10ULL) | FIELD_PREP(GENMASK(63, 56), 1ULL) |
                            FIELD_PREP(GENMASK(55, 36), sz) |
                            FIELD_PREP(GENMASK(35, 0), dva >> 12);
                pmp_mbox_send(ep, reply);
            }
        } else if (type == 0x10ULL && otype == 2ULL) {
            u64 reply = (msg & ~MGMT_TYPE) | FIELD_PREP(MGMT_TYPE, 0x30ULL);
            pmp_mbox_send(ep, reply);
        }
        return;
    }

    if (ep == PMP_ENDPOINT) {
        pmp_handle_ep20(msg);
        return;
    }
}

void hv_pmp_j804_poll(void)
{
    if (!pmp_ready)
        return;
    for (int i = 0; i < 16; i++) {
        u64 msg = 0;
        u32 ep = 0;
        if (!pmp_mbox_recv(&msg, &ep))
            break;
        pmp_poll_rx++;
        pmp_handle_msg(ep, msg);
    }
}

static bool pmp_patch_bootargs(void)
{
    u32 off = read32(J804_PMP_SRAM_BASE + PMP_BOOTARGS_OFF);
    u32 sz = read32(J804_PMP_SRAM_BASE + PMP_BOOTARGS_SIZE);
    if (!sz || off > J804_PMP_SRAM_SIZE || sz > J804_PMP_SRAM_SIZE - off || sz > 4096) {
        printf("HV: T8152 PMP: invalid bootargs header off=0x%x sz=0x%x\n", off, sz);
        return false;
    }

    u8 buf[4096];
    for (u32 i = 0; i < sz; i++)
        buf[i] = read8(J804_PMP_SRAM_BASE + off + i);

    u32 dvid = 6, pmc = 1, pmc_pmgr = 31;
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen >= 0)
        ADT_GETPROP(adt, chosen, "dram-vendor-id", &dvid);
    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    if (pmgr >= 0) {
        ADT_GETPROP(adt, pmgr, "pmc", &pmc);
        ADT_GETPROP(adt, pmgr, "pmc-pmgr", &pmc_pmgr);
    }

    struct {
        u32 key;
        u32 val;
    } patches[] = {
        {0x42444944U, (u32)board_id},         /* BDID */
        {0x44564944U, dvid},                  /* DVID */
        {0x504D435FU, pmc},                   /* PMC_ */
        {0x504D4356U, pmc_pmgr & 1U},         /* PMCV */
        {0x504D4342U, (pmc_pmgr >> 3) & 1U},  /* PMCB */
    };

    /* Pass 1: validate entire TLV list before writing anything. */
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

    /* Pass 2: patch matching records in place. */
    pos = 0;
    while (pos < sz) {
        u32 key, rlen;
        memcpy(&key, buf + pos, 4);
        memcpy(&rlen, buf + pos + 4, 4);
        for (unsigned int p = 0; p < ARRAY_SIZE(patches); p++) {
            if (patches[p].key == key) {
                u64 v64 = patches[p].val;
                memcpy(buf + pos + 8, &v64, rlen);
            }
        }
        pos += 8 + rlen;
    }

    for (u32 i = 0; i < sz; i++)
        write8(J804_PMP_SRAM_BASE + off + i, buf[i]);
    sysop("dsb sy");
    return true;
}

static bool pmp_map_dart_sbr_sid6(u64 pool_pa, u64 pool_sz)
{
    u32 tcr = read32(J804_SBR_DART_BASE + 0x1000 + 4 * J804_PMP_SID);
    u32 ttbr = read32(J804_SBR_DART_BASE + 0x1400 + 4 * J804_PMP_SID);
    if (!(ttbr & MTP_T8152_TTBR_VALID) || (tcr != 1U && tcr != 9U)) {
        printf("HV: T8152 PMP: dart-sbr SID 6 unexpected TCR=0x%x TTBR=0x%x\n", tcr, ttbr);
        return false;
    }
    u64 root = (u64)(ttbr & MTP_T8152_TTBR_ADDR) << 12;
    u64 map_hi = ram_base + mem_size_actual;
    if ((root & (MTP_DART_PAGE - 1)) ||
        !hv_t8152_carrier_ram(root, root + MTP_DART_PAGE, ram_base, map_hi)) {
        printf("HV: T8152 PMP: dart-sbr SID 6 root 0x%lx rejected\n", root);
        return false;
    }

    u64 *l3 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
    if (!l3)
        return false;
    memset(l3, 0, MTP_DART_PAGE);
    u32 pages = (u32)(pool_sz / MTP_DART_PAGE);
    for (u32 i = 0; i < pages; i++)
        l3[i] = mtp_dart_leaf_pte(pool_pa + (u64)i * MTP_DART_PAGE);
    dc_cvac_range(l3, MTP_DART_PAGE);

    u32 l2_idx = (u32)((J804_PMP_DVA_BASE >> 25) & 0x7FFU); /* 1024 */
    if (tcr == 1U) {
        /* 3-level walk: root is L2, slot 1024 -> L3. */
        u64 entry_pa = root + 8ULL * l2_idx;
        dc_civac_range((void *)entry_pa, 8);
        if (*(volatile u64 *)entry_pa & MTP_DART_VALID) {
            printf("HV: T8152 PMP: dart-sbr SID 6 L2[%u] already populated\n", l2_idx);
            return false;
        }
        *(volatile u64 *)entry_pa = mtp_dart_table_pte((u64)l3);
        dc_cvac_range((void *)entry_pa, 8);
    } else {
        /* 4-level walk: root is L1, slot 17 -> L2 -> L2[1024] -> L3. */
        u32 l1_idx = (u32)((J804_PMP_DVA_BASE >> 36) & 0x7FFU); /* 17 */
        u64 entry_pa = root + 8ULL * l1_idx;
        dc_civac_range((void *)entry_pa, 8);
        u64 cur = *(volatile u64 *)entry_pa;
        u64 *l2 = NULL;
        if (cur & MTP_DART_VALID) {
            l2 = (u64 *)(((cur & MTP_DART_OFFSET) >> 10) << 14);
        } else {
            l2 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
            if (!l2)
                return false;
            memset(l2, 0, MTP_DART_PAGE);
        }
        l2[l2_idx] = mtp_dart_table_pte((u64)l3);
        dc_cvac_range(l2, MTP_DART_PAGE);
        if (!(cur & MTP_DART_VALID)) {
            *(volatile u64 *)entry_pa = mtp_dart_table_pte((u64)l2);
            dc_cvac_range((void *)entry_pa, 8);
        }
    }
    sysop("dsb sy");
    {
        u64 route = (u64)(read32(J804_SBR_DART_BASE + J804_SBR_DART_ROUTE) & 0xFU);
        u64 lo = BIT(60) | (route << 56) | ((u64)J804_PMP_SID << 48);
        u64 hi = 0;
        dma_wmb();
        asm volatile("stp %0, %1, [%2]\n"
                     "dsb ish\n"
                     ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                     "dsb osh\n"
                     :
                     : "r"(lo), "r"(hi), "r"(J804_SBR_DART_TLBI_AP)
                     : "memory");
    }
    return true;
}

int hv_pmp_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID)
        return 0;
    if (pmp_prepared)
        return pmp_ready ? 0 : -1;
    pmp_prepared = true;

    u32 ps = read32(J804_PMP_PMGR_PS);
    if ((ps & 0xFFU) != 0xFFU) {
        printf("HV: T8152 PMP: PMGR 0x%lx = 0x%x (not powered); skipping PMP\n", J804_PMP_PMGR_PS,
               ps);
        return -1;
    }

    u32 ctrl = read32(J804_PMP_ASC_BASE + 0x44);
    if (ctrl & BIT(4)) {
        printf("HV: T8152 PMP: already running (ASC ctrl 0x%x)\n", ctrl);
        pmp_ready = true;
        return 0;
    }

    pmp_nub_node = adt_path_offset(adt, "/arm-io/pmp/iop-pmp-nub");
    if (!pmp_patch_bootargs())
        return -1;

    pmp_ioreg_lens = calloc(PMP_MAX_IOREGS, sizeof(u32));
    if (!pmp_ioreg_lens)
        return -1;

    pmp_pool = memalign(SZ_16K, J804_PMP_POOL_SZ);
    if (!pmp_pool)
        return -1;
    dc_civac_range(pmp_pool, J804_PMP_POOL_SZ);
    sysop("dsb sy");
    mmu_add_mapping((u64)pmp_pool, (u64)pmp_pool, J804_PMP_POOL_SZ, MAIR_IDX_NORMAL_NC, PERM_RW);
    memset(pmp_pool, 0, J804_PMP_POOL_SZ);
    sysop("dsb sy");

    if (!pmp_map_dart_sbr_sid6((u64)pmp_pool, J804_PMP_POOL_SZ))
        return -1;

    /* Release PMP CPU, send RTKit wake (IOP_PWR=INIT 0x220), and run polled RTKit v12 boot. */
    write32(J804_PMP_ASC_BASE + 0x44, ctrl | BIT(4));
    sysop("dsb sy");
    pmp_mbox_send(RTKIT_EP_MGMT, FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) | 0x220ULL);

    u64 deadline = timeout_calculate(3000000);
    bool ep20_started = false;
    u64 ep20_idle_until = 0;
    u32 rx_cnt = 0;
    u32 rx_eps[16];
    u64 rx_msgs[16];

    while (!timeout_expired(deadline)) {
        u64 msg = 0;
        u32 ep = 0;
        if (pmp_mbox_recv(&msg, &ep)) {
            if (rx_cnt < 16) {
                rx_eps[rx_cnt] = ep;
                rx_msgs[rx_cnt] = msg;
            }
            rx_cnt++;
            pmp_handle_msg(ep, msg);
            if (pmp_iop_ready && pmp_ap_ready && !ep20_started) {
                u64 start = FIELD_PREP(MGMT_TYPE, MGMT_MSG_START_EP) | BIT(1) |
                            FIELD_PREP(GENMASK(39, 32), PMP_ENDPOINT);
                pmp_mbox_send(RTKIT_EP_MGMT, start);
                ep20_started = true;
                ep20_idle_until = timeout_calculate(250000);
            } else if (ep20_started && ep == PMP_ENDPOINT) {
                u64 opc = (msg >> PMP_OPC_SHIFT) & 0xFFULL;
                if (opc != PMP_OPC_UPDATE_IOREG)
                    ep20_idle_until = timeout_calculate(120000);
            }
        } else {
            if (ep20_started && timeout_expired(ep20_idle_until))
                break;
            udelay(50);
        }
    }

    if (!ep20_started) {
        printf("HV: T8152 PMP: RTKit boot timed out (rx=%u iop=%d ap=%d epbm=0x%lx ctrl=0x%x "
               "sts=0x%x mbox=0x%x)\n",
               rx_cnt, pmp_iop_ready, pmp_ap_ready, pmp_ep_bitmap,
               read32(J804_PMP_ASC_BASE + 0x44), read32(J804_PMP_ASC_BASE + 0x48),
               read32(J804_PMP_MBOX_BASE + PMP_MBOX_CTRL));
        for (u32 i = 0; i < rx_cnt && i < 16; i++)
            printf("HV: T8152 PMP:   rx[%u] ep=0x%02x msg=0x%016lx\n", i, rx_eps[i], rx_msgs[i]);
        return -1;
    }

    pmp_ready = true;
    printf("HV: T8152 PMP: running (ctrl=0x%x sts=0x%x, %u ioregs / %u ADT hits, nub=%d, "
           "aop_pmgr: filt=0x%x base=0x%x sram=0x%x fr=0x%x cpu=0x%x aop_sts=0x%x)\n",
           read32(J804_PMP_ASC_BASE + 0x44), read32(J804_PMP_ASC_BASE + 0x48), pmp_ioreg_count,
           pmp_ioreg_hits, pmp_nub_node, read32(0x308284000UL), read32(0x308284040UL),
           read32(0x308284060UL), read32(0x308284080UL), read32(0x308284280UL),
           read32(0x310600048UL));
    return 0;
}
