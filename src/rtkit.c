/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "../config.h"

#include "rtkit.h"
#include "adt.h"
#include "asc.h"
#include "dart.h"
#include "iova.h"
#include "malloc.h"
#include "memory.h"
#include "sart.h"
#include "soc.h"
#include "string.h"
#include "types.h"
#include "utils.h"

#ifdef AURA_WINDOWS
#include "memory.h"
#define RTKIT_QUIET(rtk) ((rtk)->quiet)
#else
#define RTKIT_QUIET(rtk) false
#endif

#define rtkit_printf(...)                                                                          \
    do {                                                                                           \
        if (!RTKIT_QUIET(rtk)) {                                                                   \
            debug_printf("rtkit(%s): ", rtk->name);                                                \
            debug_printf(__VA_ARGS__);                                                             \
        }                                                                                          \
    } while (0)

#define RTKIT_EP_MGMT     0
#define RTKIT_EP_CRASHLOG 1
#define RTKIT_EP_SYSLOG   2
#define RTKIT_EP_DEBUG    3
#define RTKIT_EP_IOREPORT 4
#define RTKIT_EP_OSLOG    8
#ifdef AURA_WINDOWS
#define RTKIT_EP_TRACEKIT 0x0a
#endif

#define MGMT_TYPE GENMASK(59, 52)

#define MGMT_PWR_STATE GENMASK(15, 0)

#define MSG_BUFFER_REQUEST      1
#define MSG_BUFFER_REQUEST_SIZE GENMASK(51, 44)
#ifdef AURA_WINDOWS
#define MSG_BUFFER_REQUEST_IOVA GENMASK(43, 0)
#else
#define MSG_BUFFER_REQUEST_IOVA GENMASK(41, 0)
#endif

#define MSG_SYSLOG_INIT           8
#define MSG_SYSLOG_INIT_ENTRYSIZE GENMASK(39, 24)
#define MSG_SYSLOG_INIT_COUNT     GENMASK(15, 0)
#define MSG_SYSLOG_LOG            5
#define MSG_SYSLOG_LOG_INDEX      GENMASK(7, 0)

#define MSG_OSLOG_INIT 0x10
#define MSG_OSLOG_ACK  0x30

#define OSLOG_TYPE                GENMASK(63, 56)
#define OSLOG_TYPE_BUFFER_REQUEST 1
#define OSLOG_TYPE_LOG            2
#define OSLOG_LOG_RESERVED        GENMASK(55, 32)
#define OSLOG_SIZE                GENMASK(55, 36)
#define OSLOG_IOVA                GENMASK(35, 0)

#define MGMT_MSG_HELLO        1
#define MGMT_MSG_HELLO_ACK    2
#define MGMT_MSG_HELLO_MINVER GENMASK(15, 0)
#define MGMT_MSG_HELLO_MAXVER GENMASK(31, 16)

#define MGMT_MSG_IOP_PWR_STATE     6
#define MGMT_MSG_IOP_PWR_STATE_ACK 7

#define MGMT_MSG_EPMAP        8
#define MGMT_MSG_EPMAP_DONE   BIT(51)
#define MGMT_MSG_EPMAP_BASE   GENMASK(34, 32)
#define MGMT_MSG_EPMAP_BITMAP GENMASK(31, 0)

#define MGMT_MSG_EPMAP_REPLY      8
#define MGMT_MSG_EPMAP_REPLY_DONE BIT(51)
#define MGMT_MSG_EPMAP_REPLY_MORE BIT(0)

#define MGMT_MSG_AP_PWR_STATE     0xb
#define MGMT_MSG_AP_PWR_STATE_ACK 0xb
/* Sent by some coprocessors once idle, argument 0; Linux only logs it. */
#define MGMT_MSG_IDLE_NOTIFY 0xc

#define MGMT_MSG_START_EP      5
#define MGMT_MSG_START_EP_IDX  GENMASK(39, 32)
#define MGMT_MSG_START_EP_FLAG BIT(1)

#define RTKIT_MIN_VERSION 11
#define RTKIT_MAX_VERSION 12

/* Bound on an IOP power state change, for a firmware that has stopped answering. */
#define RTKIT_IOP_POWER_TIMEOUT 5000000

enum rtkit_power_state {
    RTKIT_POWER_OFF = 0x00,
    RTKIT_POWER_SLEEP = 0x01,
    RTKIT_POWER_QUIESCED = 0x10,
    RTKIT_POWER_IDLE = 0x201,
    RTKIT_POWER_ON = 0x20,
    RTKIT_POWER_INIT = 0x220,
};

struct rtkit_dev {
    char *name;

    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *dart_iovad;
    sart_dev_t *sart;
    bool sram;
    u64 phys_window_base;
    size_t phys_window_size;

    u64 dva_base;
    u32 timeout_usec;
    struct rtkit_buffer oslog_bfr;

    enum rtkit_power_state iop_power;
    enum rtkit_power_state ap_power;

    struct rtkit_buffer syslog_bfr;
    struct rtkit_buffer crashlog_bfr;
    struct rtkit_buffer ioreport_bfr;

    u32 syslog_cnt, syslog_size;

    bool crashed;
    /* The last boot attempt got no HELLO after the wakeup. */
    bool no_hello;
    /*
     * The last boot attempt got HELLO, then its IOP power wait timed out with no message of any
     * kind read during the wait and no crash.
     */
    bool iop_wait_silent;
    /* An IOP power report came during the current boot attempt. */
    bool iop_power_reported;
    /* The last IOP power state asked was sent, and the wait for its acknowledgement timed out. */
    bool iop_power_late;
    /* Messages read from the mailbox, of any kind. */
    u32 rx_count;
    /* Started warm: the firmware keeps the buffers an earlier owner gave it. */
    bool inherited;

    /* The negotiated session, for a later owner (rtkit_get_live_state()). */
    u32 version;
    u32 epmap[8];
    bool have_epmap;
    /* Last message the mailbox delivered, for the report of a wait that drags on. */
    struct asc_message last_rx;
#ifdef AURA_WINDOWS
    bool windows_mode, windows_failed, boot_started, early_ap_power;
    bool quiet, service_busy, pool_mapped, pool_premapped;
    rtkit_app_handler_t app_fn;
    void *app_ctx;
    u64 pool_base, pool_dva;
    size_t pool_size, pool_used;
    u64 oslog_phys_base;
    size_t oslog_phys_size;
    struct rtkit_buffer tracekit_bfr;
    u32 self_ack_usec;
    u8 boot_stage;
    u8 boot_fail_ep;
    u8 boot_fail_type;
    u8 boot_fail_sub;
    struct rtkit_rejection rejection;
    struct rtkit_notification_counts notifications;
    u32 ap_power_answers; /* AP power answers taken by the service (rtkit_get_ap_power()) */
#endif
};

#ifdef AURA_WINDOWS
enum rtkit_buf_fail_sub {
    RTKIT_BFR_FAIL_NONE = 0,
    RTKIT_BFR_FAIL_ADDR_UNMAPPED = 1,
    RTKIT_BFR_FAIL_DART_LOCKED = 2,
    RTKIT_BFR_FAIL_IOVA_ALLOC = 3,
    RTKIT_BFR_FAIL_DART_MAP = 4,
    RTKIT_BFR_FAIL_MEMALIGN = 5,
    RTKIT_BFR_FAIL_ASC_SEND = 6,
    RTKIT_BFR_FAIL_BAD_SIZE = 7,
    RTKIT_BFR_FAIL_DART_FAILED = 8,
    RTKIT_BFR_FAIL_NO_DART = 9,
    RTKIT_BFR_FAIL_OSLOG_OUTSIDE = 10,
    RTKIT_BFR_FAIL_SRAM_BOUNDS = 11,
    RTKIT_BFR_FAIL_DUPLICATE = 12,
};
#endif

/* The IOVA bits the session's DART translates: its buffer addresses are never cut below them. */
static u64 rtkit_iova_mask(const rtkit_dev_t *rtk)
{
    return dart_iova_mask(rtk->dart);
}

struct syslog_log {
    u32 hdr;
    u32 unk;
    char context[24];
    char msg[];
};

struct crashlog_hdr {
    u32 type;
    u32 ver;
    u32 total_size;
    u32 flags;
    u8 _padding[16];
};

struct crashlog_entry {
    u32 type;
    u32 _padding;
    u32 flags;
    u32 len;
    u8 payload[];
};

rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *asc, dart_dev_t *dart,
                        iova_domain_t *dart_iovad, sart_dev_t *sart, bool sram)
{
    if (dart && sart) {
        printf("rtkit: Cannot use both SART and DART simultaneously\n");
        return NULL;
    }

    if (dart && !dart_iovad) {
        printf("rtkit: if DART is used iovad is already required\n");
        return NULL;
    }

    if (sram && (dart || sart)) {
        printf("rtkit: cannot use SRAM with DART or SART \n");
        return NULL;
    }

    rtkit_dev_t *rtk = calloc(1, sizeof(*rtk));
    if (!rtk)
        return NULL;

    size_t name_len = strlen(name);
    rtk->name = calloc(name_len + 1, 1);
    if (!rtk->name)
        goto out_free_rtk;
    strcpy(rtk->name, name);

    rtk->asc = asc;
    rtk->dart = dart;
    rtk->dart_iovad = dart_iovad;
    rtk->sart = sart;
    rtk->sram = sram;
    rtk->iop_power = RTKIT_POWER_OFF;
    rtk->ap_power = RTKIT_POWER_OFF;
    rtk->dva_base = 0;

    int iop_node = asc_get_iop_node(asc);
    ADT_GETPROP(adt, iop_node, "asc-dram-mask", &rtk->dva_base);

    /* The already-running T8152 SMC grants firmware-owned SRAM buffers,
     * including oslog, without a DART. Bind that exception to its ADT nub
     * and the verified aperture; never accept arbitrary physical grants. */
    if (chip_id == T8152 && sram) {
        u64 base = 0;
        u64 size = 0;
        int smc_nub = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub");
        if (iop_node < 0 || iop_node != smc_nub ||
            !adt_is_compatible(adt, iop_node, "iop-nub,rtbuddy-v2") ||
            ADT_GETPROP(adt, iop_node, "region-base", &base) < 0 ||
            ADT_GETPROP(adt, iop_node, "region-size", &size) < 0 || base != 0x30de00000UL ||
            size != 0x120000) {
            rtkit_printf("unqualified T8152 SRAM aperture\n");
            free(rtk->name);
            goto out_free_rtk;
        }
        rtk->phys_window_base = base;
        rtk->phys_window_size = size;
        rtkit_printf("adopted SMC SRAM window (%#lx, %#zx)\n", base, (size_t)size);
    }

    return rtk;

out_free_rtk:
    free(rtk);
    return NULL;
}

#ifdef AURA_WINDOWS
static bool rtkit_windows_configurable(rtkit_dev_t *rtk)
{
    return rtk && !rtk->boot_started && !rtk->windows_failed && !rtk->sram && !rtk->sart &&
           ((rtk->dart && rtk->dart_iovad) || rtk->pool_premapped) && !rtk->pool_used &&
           !rtk->syslog_bfr.bfr && !rtk->crashlog_bfr.bfr && !rtk->ioreport_bfr.bfr &&
           !rtk->oslog_bfr.bfr;
}

/* The quiet service has somewhere to put grants: a physical window, or a premapped pool. */
static bool rtkit_windows_grants(const rtkit_dev_t *rtk)
{
    return rtk->phys_window_size || rtk->pool_premapped;
}

bool rtkit_set_phys_window(rtkit_dev_t *rtk, u64 base, size_t size)
{
    if (!rtkit_windows_configurable(rtk) || rtk->pool_premapped || !base || !size ||
        base > UINT64_MAX - size || rtk->phys_window_size ||
        (rtk->pool_size && base < rtk->pool_base + rtk->pool_size && rtk->pool_base < base + size))
        return false;
    rtk->windows_mode = true;
    rtk->phys_window_base = base;
    rtk->phys_window_size = size;
    return true;
}

bool rtkit_set_oslog_phys(rtkit_dev_t *rtk, u64 base, size_t size)
{
    if (!rtk || rtk->boot_started || !base || !size || base > UINT64_MAX - size ||
        rtk->oslog_phys_size || rtk->oslog_bfr.bfr)
        return false;
    rtk->oslog_phys_base = base;
    rtk->oslog_phys_size = size;
    return true;
}

bool rtkit_is_crashed(const rtkit_dev_t *rtk)
{
    return rtk && rtk->crashed;
}

void rtkit_get_boot_diag(const rtkit_dev_t *rtk, u16 *sub_out, u32 *detail_out)
{
    if (!rtk) {
        if (sub_out)
            *sub_out = 0;
        if (detail_out)
            *detail_out = 0;
        return;
    }

    u8 flags = 0;
    if (rtk->crashed)
        flags |= BIT(0);
    if (rtk->no_hello)
        flags |= BIT(1);
    if (rtk->iop_wait_silent)
        flags |= BIT(2);
    if (rtk->dart && dart_has_failed(rtk->dart))
        flags |= BIT(3);
    if (rtk->have_epmap)
        flags |= BIT(4);
    if (rtk->iop_power_reported)
        flags |= BIT(5);
    if (rtk->asc && asc_cpu_running(rtk->asc))
        flags |= BIT(6);
    if (rtk->asc && (asc_cpu_status(rtk->asc) & BIT(1)))
        flags |= BIT(7);

    u8 ep = rtk->boot_fail_ep;
    u8 type = rtk->boot_fail_type;
    if (!ep && !type && rtk->rx_count) {
        ep = (u8)(rtk->last_rx.msg1 & 0xffU);
        type = (u8)(FIELD_GET(MGMT_TYPE, rtk->last_rx.msg0) & 0xffU);
    }
    if (rtk->boot_stage == 16U && rtk->boot_fail_sub)
        type = (u8)(((rtk->boot_fail_sub & 0x0fU) << 4) | (type & 0x0fU));

    if (sub_out)
        *sub_out = ((u16)rtk->boot_stage << 8) | (u16)flags;
    if (detail_out)
        *detail_out = ((u32)ep << 16) | ((u32)type << 8) | ((u32)rtk->iop_power & 0xffU);
}

bool rtkit_set_buffer_pool(rtkit_dev_t *rtk, u64 base, size_t size)
{
    if (!rtkit_windows_configurable(rtk) || rtk->pool_mapped || !base || !size ||
        size > 16 * 1024 * 1024 || (base & (SZ_16K - 1)) || (size & (SZ_16K - 1)) ||
        base > UINT64_MAX - size ||
        (rtk->phys_window_size && base < rtk->phys_window_base + rtk->phys_window_size &&
         rtk->phys_window_base < base + size))
        return false;
    rtk->windows_mode = true;
    u64 dva;
    if (!rtkit_map(rtk, (void *)base, size, &dva)) {
        rtk->windows_failed = true;
        return false;
    }
    if ((dva & (SZ_16K - 1)) || dva > MSG_BUFFER_REQUEST_IOVA ||
        size - 1 > MSG_BUFFER_REQUEST_IOVA - dva) {
        rtkit_unmap(rtk, dva, size);
        rtk->windows_failed = true;
        return false;
    }
    rtk->pool_base = base;
    rtk->pool_dva = dva;
    rtk->pool_size = size;
    rtk->pool_mapped = true;
    return true;
}

bool rtkit_set_buffer_pool_premapped(rtkit_dev_t *rtk, u64 base, u64 dva, size_t size)
{
    if (!rtk || rtk->boot_started || rtk->windows_failed || rtk->sram || rtk->sart || rtk->dart ||
        rtk->pool_mapped || rtk->phys_window_size || rtk->pool_used || !base || !dva || !size ||
        size > 16 * 1024 * 1024 || ((base | dva | size) & (SZ_16K - 1)) ||
        base > UINT64_MAX - size || dva > MSG_BUFFER_REQUEST_IOVA ||
        size - 1 > MSG_BUFFER_REQUEST_IOVA - dva || ((dva + size - 1) >> 12) > OSLOG_IOVA)
        return false;
    rtk->windows_mode = true;
    rtk->pool_base = base;
    rtk->pool_dva = dva;
    rtk->pool_size = size;
    rtk->pool_mapped = true;
    rtk->pool_premapped = true;
    return true;
}

bool rtkit_set_app_handler(rtkit_dev_t *rtk, rtkit_app_handler_t fn, void *ctx)
{
    if (!rtkit_windows_configurable(rtk))
        return false;
    rtk->windows_mode = true;
    rtk->app_fn = fn;
    rtk->app_ctx = ctx;
    return true;
}

bool rtkit_set_early_ap_power(rtkit_dev_t *rtk, bool enable)
{
    if (!rtkit_windows_configurable(rtk))
        return false;
    rtk->windows_mode = true;
    rtk->early_ap_power = enable;
    return true;
}
#endif

void rtkit_free(rtkit_dev_t *rtk)
{
    if (!rtk)
        return;

    /* A buffer the IOMMU may still reach is kept, and so is its owner. */
    bool ok = rtkit_free_buffer(rtk, &rtk->syslog_bfr);
    ok &= rtkit_free_buffer(rtk, &rtk->crashlog_bfr);
    ok &= rtkit_free_buffer(rtk, &rtk->ioreport_bfr);
    ok &= rtkit_free_buffer(rtk, &rtk->oslog_bfr);
#ifdef AURA_WINDOWS
    ok &= rtkit_free_buffer(rtk, &rtk->tracekit_bfr);
#endif
    if (!ok)
        return;
#ifdef AURA_WINDOWS
    /* A premapped pool's DVAs belong to the caller: it is never unmapped here. */
    if (rtk->pool_mapped && !rtk->pool_premapped &&
        !rtkit_unmap(rtk, rtk->pool_dva, rtk->pool_size))
        return;
#endif
    free(rtk->name);
    free(rtk);
}

bool rtkit_send(rtkit_dev_t *rtk, const struct rtkit_message *msg)
{
    struct asc_message asc_msg;

    asc_msg.msg0 = msg->msg;
    asc_msg.msg1 = msg->ep;

    return asc_send(rtk->asc, &asc_msg);
}

/* A failed handshake can already have granted host storage to firmware. */
bool rtkit_has_owned_buffers(const rtkit_dev_t *rtk)
{
#ifdef AURA_WINDOWS
    if (rtk && rtk->pool_mapped)
        return true;
    if (rtk && rtk->tracekit_bfr.owned)
        return true;
#endif
    return rtk && (rtk->syslog_bfr.owned || rtk->crashlog_bfr.owned || rtk->ioreport_bfr.owned ||
                   rtk->oslog_bfr.owned);
}

bool rtkit_map(rtkit_dev_t *rtk, void *phys, size_t sz, u64 *dva)
{
    if (!sz || sz > (size_t)-1 - (SZ_16K - 1))
        return false;

    sz = ALIGN_UP(sz, SZ_16K);

    if (rtk->sart) {
        if (!sart_add_allowed_region(rtk->sart, phys, sz)) {
            rtkit_printf("sart_add_allowed_region failed (size 0x%lx)\n", sz);
            return false;
        }
        *dva = (u64)phys;
        return true;
    } else if (rtk->dart) {
        if (dart_has_failed(rtk->dart)) {
#ifdef AURA_WINDOWS
            rtk->boot_fail_sub = RTKIT_BFR_FAIL_DART_FAILED;
#endif
            return false;
        }
        u64 iova = iova_alloc(rtk->dart_iovad, sz);
        if (!iova) {
#ifdef AURA_WINDOWS
            rtk->boot_fail_sub = RTKIT_BFR_FAIL_IOVA_ALLOC;
#endif
            rtkit_printf("failed to alloc iova (size 0x%lx)\n", sz);
            return false;
        }

        if (dart_map(rtk->dart, iova, phys, sz) < 0) {
#ifdef AURA_WINDOWS
            if (dart_has_failed(rtk->dart))
                rtk->boot_fail_sub = RTKIT_BFR_FAIL_DART_FAILED;
            else if (dart_is_locked(rtk->dart))
                rtk->boot_fail_sub = RTKIT_BFR_FAIL_DART_LOCKED;
            else
                rtk->boot_fail_sub = RTKIT_BFR_FAIL_DART_MAP;
#endif
            rtkit_printf("failed to DART map (size 0x%lx)\n", sz);
            /* After a failed invalidation the pages may be live: keep the IOVA. */
            if (dart_has_failed(rtk->dart))
                *dva = iova | rtk->dva_base;
            else
                iova_free(rtk->dart_iovad, iova, sz);
            return false;
        }

        *dva = iova | rtk->dva_base;
        return true;
    } else {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_NO_DART;
#endif
        rtkit_printf("TODO: implement no IOMMU buffers\n");
        return false;
    }
}

bool rtkit_unmap(rtkit_dev_t *rtk, u64 dva, size_t sz)
{
    if (rtk->sart) {
        if (!sart_remove_allowed_region(rtk->sart, (void *)dva, sz)) {
            rtkit_printf("sart_remove_allowed_region failed (size 0x%lx)\n", sz);
            return false;
        }
        return true;
    } else if (rtk->dart) {
        dva &= ~rtk->dva_base;
        /* The address as rtkit_map() mapped it: a flush needs all of it. */
        if (!dart_unmap_checked(rtk->dart, dva, sz))
            return false;
        iova_free(rtk->dart_iovad, dva, sz);
        return true;
    } else {
        rtkit_printf("TODO: implement no IOMMU buffers\n");
        return false;
    }
}

bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz)
{
    if (rtk->dart && dart_has_failed(rtk->dart)) {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_DART_FAILED;
#endif
        return false;
    }
    if (!sz || sz > (size_t)-1 - (SZ_16K - 1)) {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_BAD_SIZE;
#endif
        return false;
    }

    size_t alloc_sz = ALIGN_UP(sz, SZ_16K);
#ifdef AURA_WINDOWS
    if (rtk->windows_mode) {
        if (rtk->windows_failed || !rtk->pool_mapped || bfr->bfr ||
            rtk->pool_used > rtk->pool_size || alloc_sz > rtk->pool_size - rtk->pool_used) {
            rtk->boot_fail_sub = RTKIT_BFR_FAIL_IOVA_ALLOC;
            return false;
        }
        bfr->bfr = (void *)(rtk->pool_base + rtk->pool_used);
        bfr->dva = rtk->pool_dva + rtk->pool_used;
        bfr->sz = alloc_sz;
        bfr->owned = bfr->pooled = true;
        rtk->pool_used += alloc_sz;
        memset(bfr->bfr, 0, alloc_sz);
        dc_cvac_range(bfr->bfr, alloc_sz);
        sysop("dsb sy");
        return true;
    }
#endif
    bfr->bfr = memalign(SZ_16K, alloc_sz);
    if (!bfr->bfr) {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_MEMALIGN;
#endif
        rtkit_printf("unable to allocate %zu buffer\n", sz);
        return false;
    }

    memset(bfr->bfr, 0, alloc_sz);
    /* A coprocessor that does not see the caches must find zeroes, and later lose none of what it
     * wrote to them. */
    dc_cvac_range(bfr->bfr, alloc_sz);
    sysop("dsb sy");
    bfr->sz = alloc_sz;
    bfr->owned = true;
#ifdef AURA_WINDOWS
    bfr->pooled = false;
#endif
    if (!rtkit_map(rtk, bfr->bfr, alloc_sz, &bfr->dva))
        goto error;

    return true;

error:
    /* A failed map can leave translations to this allocation published. */
    if (rtk->dart && dart_has_failed(rtk->dart))
        return false;
    free(bfr->bfr);
    memset(bfr, 0, sizeof(*bfr));
    return false;
}

bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr)
{
    if (!bfr->bfr || !bfr->owned) {
        memset(bfr, 0, sizeof(*bfr));
        return true;
    }

#ifdef AURA_WINDOWS
    if (bfr->pooled) {
        /* Pool mappings outlive individual grants; never recycle a live slice. */
        memset(bfr, 0, sizeof(*bfr));
        return true;
    }
#endif

    if (!rtkit_unmap(rtk, bfr->dva, bfr->sz))
        return false;

    free(bfr->bfr);
    memset(bfr, 0, sizeof(*bfr));
    return true;
}

static bool rtkit_handle_buffer_request(rtkit_dev_t *rtk, struct rtkit_message *msg,
                                        struct rtkit_buffer *bfr)
{
    size_t n_4kpages = FIELD_GET(MSG_BUFFER_REQUEST_SIZE, msg->msg);
    size_t sz = n_4kpages << 12;
    u64 addr = FIELD_GET(MSG_BUFFER_REQUEST_IOVA, msg->msg);
#ifdef AURA_WINDOWS
    rtk->boot_fail_sub = RTKIT_BFR_FAIL_NONE;
#endif

#ifdef AURA_WINDOWS
    if (bfr->bfr || bfr->sz || !sz) {
        if (rtk->phys_window_size) {
            rtk->boot_fail_sub = !sz ? RTKIT_BFR_FAIL_BAD_SIZE : RTKIT_BFR_FAIL_DUPLICATE;
            return false;
        }
        rtkit_printf("ignoring %s buffer request (ep 0x%x, size 0x%zx)\n",
                     (bfr->bfr || bfr->sz) ? "duplicate" : "zero-size", msg->ep, sz);
        return true;
    }
#else
    if (bfr->bfr || !sz) {
        if (rtk->phys_window_size)
            return false;
        rtkit_printf("ignoring %s buffer request (ep 0x%x, size 0x%zx)\n",
                     bfr->bfr ? "duplicate" : "zero-size", msg->ep, sz);
        return true;
    }
#endif

#ifdef AURA_WINDOWS
    if (rtk->windows_mode && addr && rtk->pool_premapped) {
        /*
         * Pool-only (the T8152 MTP): a preset address cannot be honoured (no DART here, no
         * window), so it is ignored, as our Linux driver's shmem_setup does: a pool slice is
         * granted below and its DVA is the reply, which the IOP then uses.
         */
        if (rtk->notifications.presets_replaced != UINT64_MAX)
            rtk->notifications.presets_replaced++;
        addr = 0;
    }
    if (rtk->windows_mode && addr) {
        if (!rtk->phys_window_size || addr < rtk->phys_window_base ||
            addr - rtk->phys_window_base >= rtk->phys_window_size ||
            sz > rtk->phys_window_size - (addr - rtk->phys_window_base)) {
            rtk->boot_fail_sub = RTKIT_BFR_FAIL_SRAM_BOUNDS;
            return false;
        }
        *bfr = (struct rtkit_buffer){.bfr = (void *)addr, .dva = addr, .sz = sz};
        return true;
    }
#endif

    if (rtk->sram) {
        if (!addr || (rtk->phys_window_size &&
                      (addr < rtk->phys_window_base ||
                       addr - rtk->phys_window_base >= rtk->phys_window_size ||
                       sz > rtk->phys_window_size - (addr - rtk->phys_window_base)))) {
#ifdef AURA_WINDOWS
            rtk->boot_fail_sub = RTKIT_BFR_FAIL_SRAM_BOUNDS;
#endif
            rtkit_printf("SRAM buffers needs to be provided by the IOP\n");
            return false;
        }
        bfr->dva = addr;
        bfr->bfr = (void *)addr;
        bfr->sz = sz;
        bfr->owned = false;
        return true;
    } else if (addr) {
        if (!rtk->dart) {
#ifdef AURA_WINDOWS
            rtk->boot_fail_sub = RTKIT_BFR_FAIL_NO_DART;
#endif
            return false;
        }
        u64 dva = addr & ~rtk->dva_base;
        void *phys = dart_translate_range(rtk->dart, dva & rtkit_iova_mask(rtk), sz);
        if (!phys) {
#ifdef AURA_WINDOWS
            /*
             * Match Linux apple_rtkit_crashlog_rx() / ioreport_rx() / syslog_rx(): firmware
             * (such as T6031 PMP 27.2) may place crashlog or diagnostic buffers in its own
             * SRAM/private memory outside the host DART. During handshake outside windows_mode,
             * accept the firmware-owned placement without sending a reply and continue boot.
             */
            if (!rtk->windows_mode &&
                (msg->ep == RTKIT_EP_CRASHLOG || msg->ep == RTKIT_EP_SYSLOG ||
                 msg->ep == RTKIT_EP_IOREPORT || msg->ep == RTKIT_EP_TRACEKIT)) {
                bfr->dva = dva;
                bfr->bfr = NULL;
                bfr->sz = sz;
                bfr->owned = false;
                rtkit_printf("firmware-owned buffer (ep 0x%x, dva %#lx, size %#zx)\n", msg->ep, dva,
                             sz);
                return true;
            }
            rtk->boot_fail_sub = RTKIT_BFR_FAIL_ADDR_UNMAPPED;
#endif
            rtkit_printf("pre-allocated buffer (ep 0x%x) isn't mapped contiguously\n", msg->ep);
            return false;
        }
        bfr->dva = dva;
        bfr->bfr = phys;
        bfr->sz = sz;
        bfr->owned = false;
        return true;

    } else {
        if (!rtkit_alloc_buffer(rtk, bfr, sz)) {
            rtkit_printf("unable to allocate buffer\n");
            return false;
        }
    }

    struct asc_message reply;
    reply.msg1 = msg->ep;
    reply.msg0 = FIELD_PREP(MGMT_TYPE, MSG_BUFFER_REQUEST);
    reply.msg0 |= FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, n_4kpages);
    reply.msg0 |= FIELD_PREP(MSG_BUFFER_REQUEST_IOVA, bfr->dva | rtk->dva_base);

    if (!asc_send(rtk->asc, &reply)) {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_ASC_SEND;
#endif
        rtkit_printf("unable to send buffer reply\n");
        rtkit_free_buffer(rtk, bfr);
        return false;
    }

    return true;
}

static bool rtkit_handle_oslog_request(rtkit_dev_t *rtk, struct rtkit_message *msg)
{
    size_t sz = FIELD_GET(OSLOG_SIZE, msg->msg);
    u64 addr = FIELD_GET(OSLOG_IOVA, msg->msg) << 12;
    struct rtkit_buffer *bfr = &rtk->oslog_bfr;
#ifdef AURA_WINDOWS
    rtk->boot_fail_sub = RTKIT_BFR_FAIL_NONE;
#endif

    if (bfr->bfr) {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_DUPLICATE;
#endif
        rtkit_printf("duplicate oslog buffer request %lx\n", msg->msg);
        return false;
    }
#ifdef AURA_WINDOWS
    /* Pool-only: the preset is replaced by a pool slice, as for the other buffers. */
    if (rtk->windows_mode && addr && rtk->pool_premapped) {
        if (rtk->notifications.presets_replaced != UINT64_MAX)
            rtk->notifications.presets_replaced++;
        addr = 0;
    }
#endif

    if (addr) {
        if (rtk->phys_window_size && sz && addr >= rtk->phys_window_base &&
            addr - rtk->phys_window_base < rtk->phys_window_size &&
            sz <= rtk->phys_window_size - (addr - rtk->phys_window_base)) {
            /* As for SRAM buffers, the address is physical and the IOP owns
             * it: the T8152 SMC pre-allocates its oslog inside an
             * SPTM-protected window and only needs the address echoed back. */
            bfr->dva = addr;
            bfr->bfr = (void *)addr;
            bfr->sz = sz;
            bfr->owned = false;
            rtkit_printf("pre-allocated oslog buffer (phys %#lx, size %#zx)\n", addr, sz);
            return true;
        }
#ifdef AURA_WINDOWS
        if (rtk->oslog_phys_size && sz && addr >= rtk->oslog_phys_base &&
            addr - rtk->oslog_phys_base < rtk->oslog_phys_size &&
            sz <= rtk->oslog_phys_size - (addr - rtk->oslog_phys_base)) {
            bfr->dva = addr;
            bfr->bfr = (void *)addr;
            bfr->sz = sz;
            bfr->owned = false;
            rtkit_printf("pre-allocated oslog carveout (phys %#lx, size %#zx)\n", addr, sz);
            return true;
        }
#endif
        if (rtk->dart && sz && addr <= UINT64_MAX - sz) {
#ifdef AURA_WINDOWS
            if (rtk->windows_mode)
                return false;
#endif
            u64 dva = addr & ~rtk->dva_base;
            /* The RTKit buffer API requires one contiguous host mapping. */
            void *phys = dart_translate_range(rtk->dart, dva & rtkit_iova_mask(rtk), sz);
            if (!phys) {
#ifdef AURA_WINDOWS
                rtk->boot_fail_sub = RTKIT_BFR_FAIL_ADDR_UNMAPPED;
#endif
                rtkit_printf("oslog DART buffer is not mapped contiguously\n");
                return false;
            }
            bfr->dva = dva;
            bfr->bfr = phys;
            bfr->sz = sz;
            rtkit_printf("pre-allocated oslog buffer (dva %#lx, phys %p, size %#zx)\n", dva,
                         bfr->bfr, sz);
            return true;
        }
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_OSLOG_OUTSIDE;
#endif
        rtkit_printf("oslog buffer request outside mapped DART (%#lx, %#zx)\n", addr, sz);
        return false;
    }

    if (!sz) {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_BAD_SIZE;
#endif
        rtkit_printf("empty oslog buffer request %lx\n", msg->msg);
        return false;
    }

    if (!rtkit_alloc_buffer(rtk, bfr, sz)) {
        rtkit_printf("unable to allocate oslog buffer\n");
        return false;
    }

    struct asc_message reply;
    reply.msg1 = RTKIT_EP_OSLOG;
    reply.msg0 = FIELD_PREP(OSLOG_TYPE, OSLOG_TYPE_BUFFER_REQUEST);
    reply.msg0 |= FIELD_PREP(OSLOG_SIZE, sz);
    reply.msg0 |= FIELD_PREP(OSLOG_IOVA, bfr->dva >> 12);
    if (!asc_send(rtk->asc, &reply)) {
#ifdef AURA_WINDOWS
        rtk->boot_fail_sub = RTKIT_BFR_FAIL_ASC_SEND;
#endif
        rtkit_printf("unable to send oslog buffer reply\n");
#ifdef AURA_WINDOWS
        if (!rtk->windows_mode)
#endif
            rtkit_free_buffer(rtk, bfr);
        return false;
    }

    rtkit_printf("oslog buffer (dva %#lx, phys %p, size %#zx)\n", bfr->dva, bfr->bfr, sz);
    return true;
}

/*
 * A warm-started firmware keeps the crash log buffer an earlier owner gave it, and its crash
 * message names that buffer. Under SART the address is physical: the log is read from it only
 * when the whole buffer lies inside one SART entry (memory an earlier stage granted this
 * firmware, put back before the start), and the buffer is never freed, as it isn't ours.
 */
static void rtkit_adopt_crashlog(rtkit_dev_t *rtk, const struct rtkit_message *msg)
{
    u64 pa = FIELD_GET(MSG_BUFFER_REQUEST_IOVA, msg->msg) & ~rtk->dva_base;
    size_t sz = FIELD_GET(MSG_BUFFER_REQUEST_SIZE, msg->msg) << 12;

    rtkit_printf("crash message %#lx\n", (unsigned long)msg->msg);
    if (rtk->crashlog_bfr.bfr || !rtk->sart || !pa || !sz)
        return;
    if (!sart_covers(rtk->sart, pa, sz)) {
        rtkit_printf("crash log %#lx+%#zx is outside the SART entries; not read\n",
                     (unsigned long)pa, sz);
        return;
    }
    dc_civac_range((void *)pa, sz);
    rtk->crashlog_bfr = (struct rtkit_buffer){.bfr = (void *)pa, .dva = pa, .sz = sz};
}

#ifdef AURA_WINDOWS
static bool rtkit_windows_reject(rtkit_dev_t *rtk, const struct asc_message *wire,
                                 enum rtkit_rejection_reason reason)
{
    if (rtk->rejection.reason == RTKIT_REJECT_NONE)
        rtk->rejection = (struct rtkit_rejection){reason, wire->msg0, wire->msg1};
    return false;
}

bool rtkit_get_first_rejection(const rtkit_dev_t *rtk, struct rtkit_rejection *out)
{
    if (!rtk || !out)
        return false;
    *out = rtk->rejection;
    return out->reason != RTKIT_REJECT_NONE;
}

bool rtkit_get_notification_counts(const rtkit_dev_t *rtk, struct rtkit_notification_counts *out)
{
    if (!rtk || !out)
        return false;
    *out = rtk->notifications;
    return true;
}

/* This path never interprets firmware-owned log memory. Each supported message
 * needs at most one TX slot, reserved by the sole ASC owner's capacity check. */
static bool rtkit_windows_message(rtkit_dev_t *rtk, const struct asc_message *wire)
{
    if (wire->msg1 >= 0x100)
        return rtkit_windows_reject(rtk, wire, RTKIT_REJECT_ENDPOINT_RANGE);
    /* The public MTP boot caller ignores unowned app notifications while
     * waiting for DockChannel INIT. DEBUG is also a known no-reply endpoint.
     * They still consume the caller's bounded mailbox budget. */
    if (wire->msg1 >= 0x20 || wire->msg1 == RTKIT_EP_DEBUG) {
        u64 *count = wire->msg1 >= 0x20 ? &rtk->notifications.app : &rtk->notifications.debug;
        if (*count != UINT64_MAX)
            ++*count;
        /* The owner's handler records the message; it never sends from inside the service. */
        if (wire->msg1 >= 0x20 && rtk->app_fn)
            rtk->app_fn(rtk->app_ctx, (u8)wire->msg1, wire->msg0);
        return true;
    }
    struct rtkit_message msg = {.ep = wire->msg1, .msg = wire->msg0};
    u32 type = FIELD_GET(MGMT_TYPE, msg.msg);
    switch (msg.ep) {
        case RTKIT_EP_MGMT:
            if (type == MGMT_MSG_IOP_PWR_STATE_ACK) {
                rtk->iop_power = FIELD_GET(MGMT_PWR_STATE, msg.msg);
            } else if (type == MGMT_MSG_AP_PWR_STATE_ACK) {
                rtk->ap_power = FIELD_GET(MGMT_PWR_STATE, msg.msg);
                __atomic_add_fetch(&rtk->ap_power_answers, 1, __ATOMIC_RELEASE);
            } else if (type == MGMT_MSG_IDLE_NOTIFY) {
                /* After an AP idle (hv_s2r_mtp.h, 7): counted, never answered. */
                if (rtk->notifications.idle_notify != UINT64_MAX)
                    rtk->notifications.idle_notify++;
            } else {
                return false;
            }
            return true;
        case RTKIT_EP_SYSLOG:
            if (type == MSG_BUFFER_REQUEST)
                return rtkit_handle_buffer_request(rtk, &msg, &rtk->syslog_bfr);
            if (type == MSG_SYSLOG_INIT) {
                rtk->syslog_cnt = FIELD_GET(MSG_SYSLOG_INIT_COUNT, msg.msg);
                rtk->syslog_size = FIELD_GET(MSG_SYSLOG_INIT_ENTRYSIZE, msg.msg);
                return rtk->syslog_cnt && rtk->syslog_size;
            }
            if (type == MSG_SYSLOG_LOG) {
                u64 stride = rtk->syslog_size + sizeof(struct syslog_log);
                if (!rtk->syslog_bfr.bfr || !rtk->syslog_cnt || !rtk->syslog_size ||
                    FIELD_GET(MSG_SYSLOG_LOG_INDEX, msg.msg) >= rtk->syslog_cnt ||
                    stride * rtk->syslog_cnt > rtk->syslog_bfr.sz)
                    return false;
                return asc_send(rtk->asc, wire);
            }
            return false;
        case RTKIT_EP_CRASHLOG:
            if (type != MSG_BUFFER_REQUEST)
                return false;
            if (rtk->crashlog_bfr.bfr) {
                rtk->crashed = true;
                return false;
            }
            return rtkit_handle_buffer_request(rtk, &msg, &rtk->crashlog_bfr);
        case RTKIT_EP_IOREPORT:
            if (type == MSG_BUFFER_REQUEST)
                return rtkit_handle_buffer_request(rtk, &msg, &rtk->ioreport_bfr);
            if (type == 8 || type == 0xc)
                return asc_send(rtk->asc, wire);
            return false;
        case RTKIT_EP_OSLOG:
            if (FIELD_GET(OSLOG_TYPE, msg.msg) == OSLOG_TYPE_BUFFER_REQUEST)
                return rtkit_handle_oslog_request(rtk, &msg);
            /* Never a grant: the payload is not read. */
            if (rtk->notifications.oslog_notifications != UINT64_MAX)
                rtk->notifications.oslog_notifications++;
            /* The cumulative count of log writes is echoed as in rtkit_recv(): with one
             * outstanding the MTP leaves the next AP power notice unanswered, and the SoC
             * can't sleep (hv_s2r_mtp.h, 1). Every other message is only counted. */
            if (FIELD_GET(OSLOG_TYPE, msg.msg) == OSLOG_TYPE_LOG && !(msg.msg & OSLOG_LOG_RESERVED))
                return asc_send(rtk->asc, wire);
            return true;
        default:
            return rtkit_windows_reject(rtk, wire, RTKIT_REJECT_SYSTEM_ENDPOINT);
    }
}

int rtkit_service_quiet(rtkit_dev_t *rtk, int max_msgs)
{
    if (!rtk || !rtk->windows_mode || !rtk->boot_started || !rtk->pool_mapped ||
        !rtkit_windows_grants(rtk) || rtk->windows_failed || rtk->crashed || max_msgs < 1 ||
        max_msgs > 64 || __atomic_test_and_set(&rtk->service_busy, __ATOMIC_ACQUIRE))
        return -1;
    int count = 0;
    rtk->quiet = true;
    while (count < max_msgs && asc_can_recv(rtk->asc)) {
        if (!asc_can_send(rtk->asc))
            break;
        struct asc_message msg;
        if (!asc_recv(rtk->asc, &msg))
            break;
        count++;
        if (!rtkit_windows_message(rtk, &msg)) {
            rtkit_windows_reject(rtk, &msg,
                                 rtk->crashed ? RTKIT_REJECT_CRASH : RTKIT_REJECT_MESSAGE);
            rtk->windows_failed = true;
            count = -1;
            break;
        }
    }
    rtk->quiet = false;
    __atomic_clear(&rtk->service_busy, __ATOMIC_RELEASE);
    return count;
}

bool rtkit_send_quiet(rtkit_dev_t *rtk, u8 ep, u64 msg)
{
    if (!rtk || !rtk->windows_mode || !rtk->boot_started || rtk->windows_failed || rtk->crashed ||
        !asc_can_send(rtk->asc))
        return false;
    struct asc_message m = {.msg0 = msg, .msg1 = ep};
    return asc_send(rtk->asc, &m);
}

bool rtkit_send_ap_power_quiet(rtkit_dev_t *rtk, bool on)
{
    return rtkit_send_quiet(rtk, RTKIT_EP_MGMT,
                            FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) |
                                FIELD_PREP(MGMT_PWR_STATE, on ? RTKIT_POWER_ON : RTKIT_POWER_IDLE));
}

void rtkit_get_ap_power(const rtkit_dev_t *rtk, u32 *answers, u32 *state)
{
    *answers = __atomic_load_n(&rtk->ap_power_answers, __ATOMIC_ACQUIRE);
    *state = rtk->ap_power;
}

static bool rtkit_windows_send(rtkit_dev_t *rtk, const struct asc_message *msg, u64 deadline)
{
    do {
        if (timeout_expired(deadline))
            return false;
    } while (!asc_can_send(rtk->asc));
    return asc_send(rtk->asc, msg);
}

static bool rtkit_windows_recv(rtkit_dev_t *rtk, struct asc_message *msg, u64 deadline)
{
    do {
        if (timeout_expired(deadline))
            return false;
    } while (!asc_can_recv(rtk->asc));
    return asc_recv(rtk->asc, msg);
}

static bool rtkit_windows_boot(rtkit_dev_t *rtk, u32 usec)
{
    if (!usec || rtk->boot_started || rtk->windows_failed || !rtk->early_ap_power ||
        !rtk->pool_mapped || !rtkit_windows_grants(rtk))
        return false;
    rtk->boot_started = true;
    rtk->no_hello = false;
    u64 deadline = timeout_calculate(usec);
    asc_cpu_start(rtk->asc);
    struct asc_message msg = {
        .msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) | RTKIT_POWER_INIT,
        .msg1 = RTKIT_EP_MGMT,
    };
    if (!rtkit_windows_send(rtk, &msg, deadline) || !rtkit_windows_recv(rtk, &msg, deadline) ||
        msg.msg1 != RTKIT_EP_MGMT || FIELD_GET(MGMT_TYPE, msg.msg0) != MGMT_MSG_HELLO)
        goto fail;
    u32 min_ver = FIELD_GET(MGMT_MSG_HELLO_MINVER, msg.msg0);
    u32 max_ver = FIELD_GET(MGMT_MSG_HELLO_MAXVER, msg.msg0);
    if (min_ver > max_ver || min_ver > RTKIT_MAX_VERSION || max_ver < RTKIT_MIN_VERSION)
        goto fail;
    u32 version = min(max_ver, RTKIT_MAX_VERSION);
    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO_ACK) |
               FIELD_PREP(MGMT_MSG_HELLO_MINVER, version) |
               FIELD_PREP(MGMT_MSG_HELLO_MAXVER, version);
    if (!rtkit_windows_send(rtk, &msg, deadline))
        goto fail;
    u32 endpoints = 0, seen_maps = 0;
    bool done = false;
    while (!done) {
        if (!rtkit_windows_recv(rtk, &msg, deadline) || msg.msg1 != RTKIT_EP_MGMT)
            goto fail;
        u32 type = FIELD_GET(MGMT_TYPE, msg.msg0);
        if (type == MGMT_MSG_IOP_PWR_STATE_ACK || type == MGMT_MSG_AP_PWR_STATE_ACK) {
            if (!rtkit_windows_message(rtk, &msg))
                goto fail;
            continue;
        }
        if (type != MGMT_MSG_EPMAP)
            goto fail;
        u32 base = FIELD_GET(MGMT_MSG_EPMAP_BASE, msg.msg0);
        if (seen_maps & BIT(base))
            goto fail;
        seen_maps |= BIT(base);
        if (!base)
            endpoints = FIELD_GET(MGMT_MSG_EPMAP_BITMAP, msg.msg0);
        done = msg.msg0 & MGMT_MSG_EPMAP_DONE;
        msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_EPMAP_REPLY) |
                   FIELD_PREP(MGMT_MSG_EPMAP_BASE, base) |
                   (done ? MGMT_MSG_EPMAP_REPLY_DONE : MGMT_MSG_EPMAP_REPLY_MORE);
        if (!rtkit_windows_send(rtk, &msg, deadline))
            goto fail;
    }
    /* Keep the existing known endpoint order, then start other advertised
     * system endpoints as required by MTP. Never start app endpoints here. */
    const u8 known[] = {RTKIT_EP_DEBUG, RTKIT_EP_CRASHLOG, RTKIT_EP_SYSLOG, RTKIT_EP_IOREPORT,
                        RTKIT_EP_OSLOG};
    for (unsigned i = 0; i < sizeof(known) + 31; i++) {
        u8 ep = i < sizeof(known) ? known[i] : i - sizeof(known) + 1;
        if (!(endpoints & BIT(ep)))
            continue;
        endpoints &= ~BIT(ep);
        msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_START_EP) | MGMT_MSG_START_EP_FLAG |
                   FIELD_PREP(MGMT_MSG_START_EP_IDX, ep);
        if (!rtkit_windows_send(rtk, &msg, deadline))
            goto fail;
    }
    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) | RTKIT_POWER_ON;
    if (!rtkit_windows_send(rtk, &msg, deadline))
        goto fail;
    while (rtk->iop_power != RTKIT_POWER_ON || rtk->ap_power != RTKIT_POWER_ON) {
        if (timeout_expired(deadline) || rtkit_service_quiet(rtk, 1) < 0)
            goto fail;
    }
    if (!timeout_expired(deadline))
        return true;
fail:
    rtk->windows_failed = true;
    return false;
}
#endif
static void rtkit_crashed(rtkit_dev_t *rtk)
{
    const u8 *base = rtk->crashlog_bfr.bfr;
    rtk->crashed = true;

    rtkit_printf("IOP crashed!\n");

    /* No buffer: a warm start whose crash message named none under SART (see above). */
    if (!base)
        return;

    /* The firmware writes the log; every read stays inside the buffer it was given. */
    struct crashlog_hdr hdr;
    if (rtk->crashlog_bfr.sz < sizeof(hdr)) {
        rtkit_printf("crashlog buffer too small (%#zx)\n", rtk->crashlog_bfr.sz);
        return;
    }
    /* Behind a DART the log is in RAM, and may not have gone through the caches. */
    if (rtk->dart) {
        dc_civac_range(rtk->crashlog_bfr.bfr, rtk->crashlog_bfr.sz);
        sysop("dsb sy");
    }
    memcpy(&hdr, base, sizeof(hdr));
    if (hdr.type != 'CLHE') {
        rtkit_printf("bad crashlog header 0x%x @ %p\n", hdr.type, base);
        return;
    }

    const u8 *end = base + rtk->crashlog_bfr.sz;
    const u8 *cur = base + sizeof(hdr);

    rtkit_printf("== CRASH INFO ==\n");
    while ((size_t)(end - cur) >= sizeof(struct crashlog_entry)) {
        struct crashlog_entry e;
        memcpy(&e, cur, sizeof(e));
        if (e.type == 'CLHE')
            break;

        size_t room = (size_t)(end - cur);
        if (e.len < sizeof(e) || e.len > room) {
            rtkit_printf("  bad crashlog entry length %#x @ %p\n", e.len, cur);
            break;
        }
        switch (e.type) {
            case 'Cstr': {
                size_t n = e.len - sizeof(e);

                if (n > 4) {
                    size_t max_len = n - 4;
                    if (max_len > INT_MAX)
                        max_len = INT_MAX;
                    rtkit_printf("  Message %d: %.*s\n", cur[sizeof(e)],
                                 (int)strnlen((const char *)(cur + sizeof(e) + 4), max_len),
                                 cur + sizeof(e) + 4);
                }
                break;
            }
            default:
                rtkit_printf("  0x%x\n", e.type);
                break;
        }
        cur += e.len;
    }
}

bool rtkit_can_recv(rtkit_dev_t *rtk)
{
    if (rtk->crashed)
        return false;

    return asc_can_recv(rtk->asc);
}

int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg)
{
    struct asc_message asc_msg;
    bool ok = true;

    if (rtk->crashed)
        return -1;

    while (asc_recv(rtk->asc, &asc_msg)) {
        rtk->rx_count++;
        rtk->last_rx = asc_msg;
        if (asc_msg.msg1 >= 0x100) {
            rtkit_printf("WARNING: received message for invalid endpoint %x >= 0x100\n",
                         asc_msg.msg1);
            continue;
        }

        msg->msg = asc_msg.msg0;
        msg->ep = (u8)asc_msg.msg1;

        /* if this is an app message we can just forward it to the caller */
        if (msg->ep >= 0x20)
            return 1;

        u32 msgtype = FIELD_GET(MGMT_TYPE, msg->msg);
        switch (msg->ep) {
            case RTKIT_EP_MGMT:
                switch (msgtype) {
                    case MGMT_MSG_IOP_PWR_STATE_ACK:
                        rtk->iop_power = FIELD_GET(MGMT_PWR_STATE, msg->msg);
                        rtk->iop_power_reported = true;
                        /* A warm start's only progress report: say what came and when. */
                        if (rtk->inherited)
                            rtkit_printf("IOP power state %#x\n", rtk->iop_power);
                        break;
                    case MGMT_MSG_AP_PWR_STATE_ACK:
                        rtk->ap_power = FIELD_GET(MGMT_PWR_STATE, msg->msg);
                        break;
                    default:
                        rtkit_printf("unknown management message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_SYSLOG:
                switch (msgtype) {
                    case MSG_BUFFER_REQUEST:
                        ok = ok && rtkit_handle_buffer_request(rtk, msg, &rtk->syslog_bfr);
                        break;
                    case MSG_SYSLOG_INIT:
                        rtk->syslog_cnt = FIELD_GET(MSG_SYSLOG_INIT_COUNT, msg->msg);
                        rtk->syslog_size = FIELD_GET(MSG_SYSLOG_INIT_ENTRYSIZE, msg->msg);
                        break;
                    case MSG_SYSLOG_LOG:
#ifdef RTKIT_SYSLOG
                        if (rtk->syslog_bfr.bfr) {
                            u64 index = FIELD_GET(MSG_SYSLOG_LOG_INDEX, msg->msg);
                            u64 stride = rtk->syslog_size + sizeof(struct syslog_log);
                            struct syslog_log *log = rtk->syslog_bfr.bfr + stride * index;
                            rtkit_printf("syslog: [%s]%s", log->context, log->msg);
                            if (log->msg[strlen(log->msg) - 1] != '\n')
                                printf("\n");
                        }
#endif
                        if (!asc_send(rtk->asc, &asc_msg))
                            rtkit_printf("failed to ack syslog\n");
                        break;
                    default:
                        rtkit_printf("unknown syslog message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_CRASHLOG:
                switch (msgtype) {
                    case MSG_BUFFER_REQUEST:
#ifdef AURA_WINDOWS
                        if (!rtk->crashlog_bfr.bfr && !rtk->crashlog_bfr.sz && !rtk->inherited) {
#else
                        if (!rtk->crashlog_bfr.bfr && !rtk->inherited) {
#endif
                            ok = ok && rtkit_handle_buffer_request(rtk, msg, &rtk->crashlog_bfr);
                        } else {
                            if (rtk->inherited)
                                rtkit_adopt_crashlog(rtk, msg);
                            rtkit_crashed(rtk);
                            return -1;
                        }
                        break;
                    default:
                        rtkit_printf("unknown crashlog message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_IOREPORT:
                switch (msgtype) {
                    case MSG_BUFFER_REQUEST:
                        ok = ok && rtkit_handle_buffer_request(rtk, msg, &rtk->ioreport_bfr);
                        break;
                    /* unknown but must be ACKed */
                    case 0x8:
                    case 0xc:
                        if (!rtkit_send(rtk, msg))
                            rtkit_printf("unable to ACK unknown ioreport message\n");
                        break;
                    default:
                        rtkit_printf("unknown ioreport message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_OSLOG:
                /*
                 * A firmware that asks for an OSLog buffer waits for the answer, on either
                 * mailbox. Without ASCWrap-v8 it is only answered through a DART, where the
                 * buffer is mapped like the other system buffers.
                 */
                if ((asc_is_v8(rtk->asc) || rtk->dart) &&
                    FIELD_GET(OSLOG_TYPE, msg->msg) == OSLOG_TYPE_BUFFER_REQUEST) {
                    ok = ok && rtkit_handle_oslog_request(rtk, msg);
                    break;
                }
                /*
                 * Channel zero reports a cumulative 32-bit count of log writes (bits 55:32
                 * clear), not a buffer offset. The firmware holds its next one until that count
                 * is echoed, and with one outstanding takes no AP power notice: a DCP then never
                 * acknowledges the quiesce of a hand-off or a stop. Echo it, as Linux's RTKit
                 * driver does, once this session has admitted the log's buffer through a DART.
                 * The log itself is not read.
                 */
                if (rtk->dart && rtk->oslog_bfr.sz &&
                    FIELD_GET(OSLOG_TYPE, msg->msg) == OSLOG_TYPE_LOG &&
                    !(msg->msg & OSLOG_LOG_RESERVED)) {
                    ok = ok && rtkit_send(rtk, msg);
                    break;
                }
                rtkit_printf("unknown oslog message %lx\n", msg->msg);
                break;
#ifdef AURA_WINDOWS
            case RTKIT_EP_DEBUG:
                break;
            case RTKIT_EP_TRACEKIT:
                if (msgtype == MSG_BUFFER_REQUEST)
                    ok = ok && rtkit_handle_buffer_request(rtk, msg, &rtk->tracekit_bfr);
                break;
#endif
            default:
                rtkit_printf("message to unknown system endpoint 0x%02x: %lx\n", msg->ep, msg->msg);
        }

        if (!ok) {
#ifdef AURA_WINDOWS
            rtk->boot_stage = 16;
            rtk->boot_fail_ep = msg->ep;
            rtk->boot_fail_type = (u8)msgtype;
#endif
            rtkit_printf("failed to handle system message 0x%02x: %lx\n", msg->ep, msg->msg);
            return -1;
        }
    }

    return 0;
}

bool rtkit_start_ep(rtkit_dev_t *rtk, u8 ep)
{
    struct asc_message msg;

    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_START_EP);
    msg.msg0 |= MGMT_MSG_START_EP_FLAG;
    msg.msg0 |= FIELD_PREP(MGMT_MSG_START_EP_IDX, ep);
    msg.msg1 = RTKIT_EP_MGMT;

    if (!asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to start endpoint 0x%02x\n", ep);
        return false;
    }

    return true;
}

/* A power wait that has not ended after a second says so, then every five seconds. */
#define RTKIT_WAIT_REPORT_FIRST_US (1 * USEC_PER_SEC)
#define RTKIT_WAIT_REPORT_EVERY_US (5 * USEC_PER_SEC)

static bool rtkit_wait_for_power(rtkit_dev_t *rtk, enum rtkit_power_state *state,
                                 enum rtkit_power_state target, u32 timeout_usec, const char *name,
                                 bool *timed_out)
{
    u64 timeout = timeout_usec ? timeout_calculate(timeout_usec) : 0;
    u64 report = timeout_calculate(RTKIT_WAIT_REPORT_FIRST_US);
    u32 rx_start = rtk->rx_count;

    if (timed_out)
        *timed_out = false;

    while (*state != target) {
        if (timeout_expired(report)) {
            /* Only says where the start is: the wait itself is unchanged. */
            rtkit_printf("%s power wait %#x (now %#x): eps %#x, +%u msgs, last %#02x %lx\n", name,
                         target, *state, rtk->epmap[0], rtk->rx_count - rx_start, rtk->last_rx.msg1,
                         rtk->last_rx.msg0);
            report = timeout_calculate(RTKIT_WAIT_REPORT_EVERY_US);
        }

        struct rtkit_message rtk_msg;
        int ret = rtkit_recv(rtk, &rtk_msg);
        if (ret == 1)
            rtkit_printf("unexpected message to non-system endpoint 0x%02x "
                         "while waiting for %s power: %lx\n",
                         rtk_msg.ep, name, rtk_msg.msg);
        else if (ret < 0)
            return false;

        /* A report read just before the deadline counts. */
        if (*state == target)
            break;
        if (timeout && timeout_expired(timeout)) {
            rtkit_printf("timed out waiting for %s power state %#x (last %#x)\n", name, target,
                         *state);
            if (timed_out)
                *timed_out = true;
            return false;
        }
    }

    return true;
}

/* The IOP power wait gave up on its timeout, with nothing read since it began. */
static bool rtkit_iop_wait_was_silent(const rtkit_dev_t *rtk, bool timed_out, u32 rx_before)
{
    return timed_out && !rtk->iop_power_reported && !rtk->crashed && rtk->rx_count == rx_before;
}

/*
 * Warm: after a power cycle under kept firmware state. The firmware says HELLO by itself, the
 * endpoint map is answered as macOS does after a wake (bit 1 added to every part but the last,
 * the last masked by warm_last_mask) and no endpoint is started again.
 */
static bool rtkit_boot_internal(rtkit_dev_t *rtk, u32 timeout_usec, bool warm, u32 warm_last_mask,
                                bool wait_ap)
{
#ifdef AURA_WINDOWS
    rtk->boot_started = true; /* Later setters must never replace live DMA policy. */
    rtk->boot_stage = 1;
    rtk->boot_fail_ep = 0;
    rtk->boot_fail_type = 0;
    rtk->boot_fail_sub = 0;
    bool init_sent = false;
#endif
    struct asc_message msg;

    rtk->no_hello = false;
    rtk->iop_wait_silent = false;
    rtk->iop_power_reported = false;

    /* After a power loss macOS turns the receive side on before the run bit (T6050 cp9d). */
    if (warm)
        asc_i2a_enable(rtk->asc, true);
    /* boot the IOP if it isn't already */
    asc_cpu_start(rtk->asc);
#ifdef AURA_WINDOWS
    /*
     * self_ack_usec (T6031/T6030 27.2 PMP, matching Linux apple_rtkit_boot_or_wake()):
     * wait briefly for an unprompted HELLO before sending SET_IOP_PWR_STATE(INIT).
     */
    bool got_hello_msg = false;
    if (!warm && rtk->self_ack_usec) {
        rtk->boot_stage = 2;
        got_hello_msg = asc_recv_timeout(rtk->asc, &msg, rtk->self_ack_usec);
    }
    if (!got_hello_msg) {
        /* can be sent unconditionally to wake up a possibly sleeping IOP */
        msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) |
                   FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_INIT);
        msg.msg1 = RTKIT_EP_MGMT;
        if (!warm) {
            if (!asc_send(rtk->asc, &msg)) {
                rtkit_printf("unable to send wakeup message\n");
                return false;
            }
            init_sent = true;
        }
        rtk->boot_stage = 2;
        if (!asc_recv_timeout(rtk->asc, &msg, USEC_PER_SEC)) {
            rtkit_printf("did not receive HELLO\n");
            rtk->no_hello = true;
            return false;
        }
    }
#else
    /* can be sent unconditionally to wake up a possibly sleeping IOP */
    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) |
               FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_INIT);
    msg.msg1 = RTKIT_EP_MGMT;
    if (!warm && !asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send wakeup message\n");
        return false;
    }

    if (!asc_recv_timeout(rtk->asc, &msg, USEC_PER_SEC)) {
        rtkit_printf("did not receive HELLO\n");
        rtk->no_hello = true;
        return false;
    }
#endif

    if (msg.msg1 != RTKIT_EP_MGMT) {
#ifdef AURA_WINDOWS
        rtk->boot_stage = 3;
        rtk->boot_fail_ep = (u8)(msg.msg1 & 0xffU);
        rtk->boot_fail_type = (u8)(FIELD_GET(MGMT_TYPE, msg.msg0) & 0xffU);
#endif
        rtkit_printf("expected HELLO but got message for EP 0x%x", msg.msg1);
        return false;
    }

    u32 msgtype;
    msgtype = FIELD_GET(MGMT_TYPE, msg.msg0);
    if (msgtype != MGMT_MSG_HELLO) {
#ifdef AURA_WINDOWS
        rtk->boot_stage = 4;
        rtk->boot_fail_ep = (u8)(msg.msg1 & 0xffU);
        rtk->boot_fail_type = (u8)(msgtype & 0xffU);
#endif
        rtkit_printf("expected HELLO but got message with type 0x%02x", msgtype);

        return false;
    }

    u32 min_ver, max_ver, want_ver;
    min_ver = FIELD_GET(MGMT_MSG_HELLO_MINVER, msg.msg0);
    max_ver = FIELD_GET(MGMT_MSG_HELLO_MAXVER, msg.msg0);
    want_ver = min(RTKIT_MAX_VERSION, max_ver);

    if (min_ver > max_ver || min_ver > RTKIT_MAX_VERSION || max_ver < RTKIT_MIN_VERSION) {
#ifdef AURA_WINDOWS
        rtk->boot_stage = 5;
        rtk->boot_fail_ep = (u8)(min_ver & 0xffU);
        rtk->boot_fail_type = (u8)(max_ver & 0xffU);
#endif
        rtkit_printf("supported versions [%d,%d] must overlap versions [%d,%d]\n",
                     RTKIT_MIN_VERSION, RTKIT_MAX_VERSION, min_ver, max_ver);
        return false;
    }

    rtkit_printf("booting with version %d\n", want_ver);
    rtk->version = want_ver;
    memset(rtk->epmap, 0, sizeof(rtk->epmap));
    rtk->have_epmap = false;

#ifdef AURA_WINDOWS
    rtk->boot_stage = 6;
#endif
    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO_ACK);
    msg.msg0 |= FIELD_PREP(MGMT_MSG_HELLO_MINVER, want_ver);
    msg.msg0 |= FIELD_PREP(MGMT_MSG_HELLO_MAXVER, want_ver);
    msg.msg1 = RTKIT_EP_MGMT;
    if (!asc_send(rtk->asc, &msg)) {
        rtkit_printf("couldn't send HELLO ack\n");
        return false;
    }

    bool has_crashlog = false;
    bool has_debug = false;
    bool has_ioreport = false;
    bool has_syslog = false;
    bool has_oslog = false;
#ifdef AURA_WINDOWS
    bool has_tracekit = false;
    unsigned int pwr_interleaved = 0;
#endif
    bool got_epmap = false;
    unsigned int epmap_msgs = 0;
    while (!got_epmap) {
#ifdef AURA_WINDOWS
        rtk->boot_stage = 7;
#endif
        if (++epmap_msgs > ARRAY_SIZE(rtk->epmap)) {
            rtkit_printf("too many endpoint map messages without DONE\n");
            return false;
        }
        if (!asc_recv_timeout(rtk->asc, &msg, USEC_PER_SEC)) {
            rtkit_printf("couldn't receive message while waiting for endpoint map\n");
            return false;
        }

        if (msg.msg1 != RTKIT_EP_MGMT) {
#ifdef AURA_WINDOWS
            rtk->boot_stage = 8;
            rtk->boot_fail_ep = (u8)(msg.msg1 & 0xffU);
            rtk->boot_fail_type = (u8)(FIELD_GET(MGMT_TYPE, msg.msg0) & 0xffU);
#endif
            rtkit_printf("expected management message while waiting for endpoint map but got "
                         "message for endpoint 0x%x\n",
                         msg.msg1);
            return false;
        }

        msgtype = FIELD_GET(MGMT_TYPE, msg.msg0);
#ifdef AURA_WINDOWS
        if (msgtype == MGMT_MSG_IOP_PWR_STATE_ACK && pwr_interleaved < 8U) {
            rtk->iop_power = FIELD_GET(MGMT_PWR_STATE, msg.msg0);
            rtk->iop_power_reported = true;
            pwr_interleaved++;
            epmap_msgs--;
            continue;
        }
        if (msgtype == MGMT_MSG_AP_PWR_STATE_ACK && pwr_interleaved < 8U) {
            rtk->ap_power = FIELD_GET(MGMT_PWR_STATE, msg.msg0);
            pwr_interleaved++;
            epmap_msgs--;
            continue;
        }
#endif
        if (msgtype != MGMT_MSG_EPMAP) {
#ifdef AURA_WINDOWS
            rtk->boot_stage = 9;
            rtk->boot_fail_ep = (u8)(msg.msg1 & 0xffU);
            rtk->boot_fail_type = (u8)(msgtype & 0xffU);
#endif
            rtkit_printf("expected endpoint map message but got 0x%x instead\n", msgtype);
            return false;
        }

        u32 bitmap = FIELD_GET(MGMT_MSG_EPMAP_BITMAP, msg.msg0);
        u32 base = FIELD_GET(MGMT_MSG_EPMAP_BASE, msg.msg0);
        rtk->epmap[base] |= bitmap;
        for (unsigned int i = 0; i < 32; i++) {
            if (bitmap & (1U << i)) {
                u8 ep_idx = 32 * base + i;

                if (ep_idx >= 0x20)
                    continue;
                switch (ep_idx) {
                    case RTKIT_EP_CRASHLOG:
                        has_crashlog = true;
                        break;
                    case RTKIT_EP_DEBUG:
                        has_debug = true;
                        break;
                    case RTKIT_EP_IOREPORT:
                        has_ioreport = true;
                        break;
                    case RTKIT_EP_SYSLOG:
                        has_syslog = true;
                        break;
                    case RTKIT_EP_OSLOG:
                        has_oslog = true;
                        break;
#ifdef AURA_WINDOWS
                    case RTKIT_EP_TRACEKIT:
                        has_tracekit = true;
                        break;
#endif
                    case RTKIT_EP_MGMT:
                        break;
                    default:
                        rtkit_printf("unknown system endpoint 0x%02x\n", ep_idx);
                }
            }
        }

        if (msg.msg0 & MGMT_MSG_EPMAP_DONE) {
            got_epmap = true;
            rtk->have_epmap = true;
        }

        msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_EPMAP_REPLY);
        msg.msg0 |= FIELD_PREP(MGMT_MSG_EPMAP_BASE, base);
        if (got_epmap)
            msg.msg0 |= MGMT_MSG_EPMAP_REPLY_DONE;
        else
            msg.msg0 |= MGMT_MSG_EPMAP_REPLY_MORE;
        if (warm)
            msg.msg0 |= got_epmap ? bitmap & warm_last_mask : bitmap | BIT(1);

        msg.msg1 = RTKIT_EP_MGMT;

#ifdef AURA_WINDOWS
        rtk->boot_stage = 10;
#endif
        if (!asc_send(rtk->asc, &msg)) {
            rtkit_printf("couldn't reply to endpoint map\n");
            return false;
        }
    }

    /* start all required system endpoints, unless they still run from before */
#ifdef AURA_WINDOWS
    rtk->boot_stage = 11;
    if (!warm && ((has_debug && !rtkit_start_ep(rtk, RTKIT_EP_DEBUG)) ||
                  (has_crashlog && !rtkit_start_ep(rtk, RTKIT_EP_CRASHLOG)) ||
                  (has_syslog && !rtkit_start_ep(rtk, RTKIT_EP_SYSLOG)) ||
                  (has_ioreport && !rtkit_start_ep(rtk, RTKIT_EP_IOREPORT)) ||
                  (has_oslog && !rtkit_start_ep(rtk, RTKIT_EP_OSLOG)) ||
                  (has_tracekit && !rtkit_start_ep(rtk, RTKIT_EP_TRACEKIT))))
        return false;
#else
    if (!warm && ((has_debug && !rtkit_start_ep(rtk, RTKIT_EP_DEBUG)) ||
                  (has_crashlog && !rtkit_start_ep(rtk, RTKIT_EP_CRASHLOG)) ||
                  (has_syslog && !rtkit_start_ep(rtk, RTKIT_EP_SYSLOG)) ||
                  (has_ioreport && !rtkit_start_ep(rtk, RTKIT_EP_IOREPORT)) ||
                  (has_oslog && !rtkit_start_ep(rtk, RTKIT_EP_OSLOG))))
        return false;
#endif

#ifdef AURA_WINDOWS
    rtk->boot_stage = 12;
#endif
    u32 rx_before = rtk->rx_count;
    bool timed_out;
#ifdef AURA_WINDOWS
    if (!warm && rtk->self_ack_usec && !init_sent && rtk->iop_power != RTKIT_POWER_ON) {
        if (!rtkit_wait_for_power(rtk, &rtk->iop_power, RTKIT_POWER_ON, rtk->self_ack_usec,
                                  "IOP-self", &timed_out)) {
            if (!timed_out)
                return false;
            msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) |
                       FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_INIT);
            msg.msg1 = RTKIT_EP_MGMT;
            if (!asc_send(rtk->asc, &msg)) {
                rtkit_printf("unable to send wakeup message\n");
                return false;
            }
        }
    }
#endif
    if (!rtkit_wait_for_power(rtk, &rtk->iop_power, RTKIT_POWER_ON, timeout_usec, "IOP",
                              &timed_out)) {
        rtk->iop_wait_silent = rtkit_iop_wait_was_silent(rtk, timed_out, rx_before);
        return false;
    }

#ifdef AURA_WINDOWS
    rtk->boot_stage = 13;
#endif
    /* this enables syslog */
    msg.msg0 =
        FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) | FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_ON);
    msg.msg1 = RTKIT_EP_MGMT;
    if (!asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send AP power message\n");
        return false;
    }

#ifdef AURA_WINDOWS
    rtk->boot_stage = 14;
#endif
    if (wait_ap &&
        !rtkit_wait_for_power(rtk, &rtk->ap_power, RTKIT_POWER_ON, timeout_usec, "AP", NULL))
        return false;

#ifdef AURA_WINDOWS
    rtk->boot_stage = 15;
#endif
    return true;
}

/* The IOVA is the DART input address: asc-dram-mask is only part of what the IOP is told. */
static void rtkit_live_add(struct rtkit_live_state *st, u32 ep, const struct rtkit_buffer *bfr)
{
    if (!bfr->bfr || !bfr->sz || st->n_buffers >= RTKIT_LIVE_MAX_BUFFERS)
        return;
    struct rtkit_live_buffer *b = &st->buffers[st->n_buffers++];
    b->ep = ep;
    b->flags = bfr->owned ? RTKIT_LIVE_BUFFER_OWNED : 0;
    b->iova = bfr->dva;
    b->phys = (u64)bfr->bfr;
    b->size = bfr->sz;
}

bool rtkit_has_endpoint(rtkit_dev_t *rtk, u32 ep)
{
    return rtk && rtk->have_epmap && ep < 32 * ARRAY_SIZE(rtk->epmap) &&
           (rtk->epmap[ep / 32] & BIT(ep % 32));
}

/* Where the IOP address @dva lands, or NULL unless the DART maps it into RAM. */
static void *rtkit_remote_page(rtkit_dev_t *rtk, u64 dva)
{
    u64 pa = (u64)dart_translate_silent(rtk->dart, dva & ~rtk->dva_base);

    if (!pa || pa < ram_base || pa - ram_base >= mem_size_actual)
        return NULL;
    return (void *)pa;
}

bool rtkit_access_remote(rtkit_dev_t *rtk, u64 dva, void *buffer, size_t size, bool to_iop)
{
    if (!rtk || !rtk->dart || !size || dva > UINT64_MAX - size)
        return false;

    for (size_t offset = 0; offset < size;) {
        u64 addr = dva + offset;
        size_t chunk = min(size - offset, SZ_16K - (addr & (SZ_16K - 1)));
        u8 *pa = rtkit_remote_page(rtk, addr);
        if (!pa || (u64)pa > UINT64_MAX - chunk || (u64)pa + chunk - ram_base > mem_size_actual)
            return false;
        offset += chunk;
    }
    if (!buffer)
        return true;

    for (size_t offset = 0; offset < size;) {
        u64 addr = dva + offset;
        size_t chunk = min(size - offset, SZ_16K - (addr & (SZ_16K - 1)));
        u8 *pa = rtkit_remote_page(rtk, addr);
        u64 cache_start = ALIGN_DOWN((u64)pa, 64ULL);
        size_t cache_len = ALIGN_UP((u64)pa + chunk, 64ULL) - cache_start;
        if (to_iop) {
            memcpy(pa, (u8 *)buffer + offset, chunk);
            dc_cvac_range((void *)cache_start, cache_len);
        } else {
            dc_civac_range((void *)cache_start, cache_len);
            dma_rmb();
            memcpy((u8 *)buffer + offset, pa, chunk);
        }
        offset += chunk;
    }
    dma_wmb();
    return true;
}

/* Only a session whose endpoint map this owner received completely can be described. */
bool rtkit_get_live_state(rtkit_dev_t *rtk, struct rtkit_live_state *st)
{
    memset(st, 0, sizeof(*st));
    if (!rtk || !rtk->have_epmap || rtk->crashed)
        return false;

    st->version = rtk->version;
    memcpy(st->epmap, rtk->epmap, sizeof(st->epmap));
    rtkit_live_add(st, RTKIT_EP_CRASHLOG, &rtk->crashlog_bfr);
    rtkit_live_add(st, RTKIT_EP_SYSLOG, &rtk->syslog_bfr);
    rtkit_live_add(st, RTKIT_EP_IOREPORT, &rtk->ioreport_bfr);
    rtkit_live_add(st, RTKIT_EP_OSLOG, &rtk->oslog_bfr);
    return true;
}

bool rtkit_boot(rtkit_dev_t *rtk)
{
#ifdef AURA_WINDOWS
    if (rtk->windows_mode)
        return false; /* Explicit mode requires one bounded boot attempt. */
#endif
    return rtkit_boot_internal(rtk, 0, false, 0, false);
}

#ifdef AURA_WINDOWS
bool rtkit_boot_or_wake_timed(rtkit_dev_t *rtk, u32 self_ack_usec, u32 timeout_usec)
{
    if (!rtk || rtk->windows_mode || !timeout_usec)
        return false;
    rtk->self_ack_usec = self_ack_usec;
    bool ok = rtkit_boot_internal(rtk, timeout_usec, false, 0, true);
    rtk->self_ack_usec = 0;
    return ok;
}
#endif

/*
 * rtkit_boot() with the IOP power report bounded: a firmware that says HELLO and then nothing
 * fails the start rather than hanging it. Nothing else changes: the AP power state isn't waited
 * for, and later calls keep their default timeouts.
 */
bool rtkit_boot_bounded(rtkit_dev_t *rtk, u32 iop_timeout_usec)
{
#ifdef AURA_WINDOWS
    if (rtk->windows_mode)
        return false; /* Explicit mode requires one bounded boot attempt. */
#endif
    if (!iop_timeout_usec) {
        rtkit_printf("bounded boot requires a nonzero timeout\n");
        return false;
    }
    return rtkit_boot_internal(rtk, iop_timeout_usec, false, 0, false);
}

/*
 * The J713's ANS (M4, macOS 27.2 firmware) answered HELLO and the endpoint map, then reported its
 * IOP power state only just after a 2 s wait gave up. Give the report 6 s: it costs nothing when
 * the firmware is quick, and a start that gives up early can't be retried cleanly.
 */
#define RTKIT_WARM_TIMEOUT_US (6 * USEC_PER_SEC)

bool rtkit_boot_warm(rtkit_dev_t *rtk, u32 last_mask)
{
#ifdef AURA_WINDOWS
    if (rtk->windows_mode)
        return false; /* Explicit mode requires one bounded boot attempt. */
#endif
    rtk->inherited = true;
    return rtkit_boot_internal(rtk, RTKIT_WARM_TIMEOUT_US, true, last_mask, true);
}

/* Boot the IOP, or adopt the session of one a previous stage left running. Such
 * an IOP already completed HELLO/EPMAP and does not repeat them, so the only
 * accepted evidence is a CPU that was running before the wakeup and no HELLO
 * in reply to it; any other boot failure stays a failure. The caller must
 * still confirm the adopted session on its own endpoint. */
bool rtkit_boot_or_adopt(rtkit_dev_t *rtk, bool *adopted)
{
    return rtkit_boot_or_adopt_timed(rtk, 0, adopted);
}

/* The same, with every wait of the boot bounded by `timeout_usec` (0: as rtkit_boot()). */
bool rtkit_boot_or_adopt_timed(rtkit_dev_t *rtk, u32 timeout_usec, bool *adopted)
{
    bool running = asc_cpu_running(rtk->asc);

    *adopted = false;
    if (timeout_usec ? rtkit_boot_timed(rtk, timeout_usec) : rtkit_boot(rtk))
        return true;
    if (!running || !rtk->no_hello)
        return false;

    rtkit_printf("running IOP sent no HELLO, adopting its session\n");
    *adopted = true;
    return true;
}

/*
 * Direct adoption for callers that expect a session a guest OS (Windows) was actively driving:
 * such an IOP may have pending async notifications or syslog traffic in its outbox, which would
 * break a fresh HELLO/EPMAP attempt. Drain up to 64 stale outbox entries and adopt directly.
 * A running CPU doesn't prove a live session (an IOP put to sleep by rtkit_quiesce() keeps its
 * run bit and answers nothing until it is woken): the caller must confirm it on its own endpoint
 * (e.g., SMC_INITIALIZE), and use rtkit_boot_or_adopt_timed() when no answer comes or this
 * returns false. Normal boots stay on rtkit_boot_or_adopt_timed().
 */
bool rtkit_adopt_running_timed(rtkit_dev_t *rtk, u32 timeout_usec)
{
    struct asc_message dummy;

    if (!asc_cpu_running(rtk->asc))
        return false;
    for (unsigned int i = 0; i < 64 && asc_can_recv(rtk->asc); i++)
        asc_recv(rtk->asc, &dummy);
    rtk->timeout_usec = timeout_usec;
    rtk->iop_power = RTKIT_POWER_ON;
    rtk->ap_power = RTKIT_POWER_ON;
    rtkit_printf("adopting live guest IOP session directly\n");
    return true;
}

bool rtkit_boot_timed(rtkit_dev_t *rtk, u32 timeout_usec)
{
    if (!timeout_usec) {
        rtkit_printf("timed boot requires a nonzero timeout\n");
        return false;
    }

    rtk->timeout_usec = timeout_usec;
#ifdef AURA_WINDOWS
    if (rtk->windows_mode)
        return rtkit_windows_boot(rtk, timeout_usec);
#endif
    return rtkit_boot_internal(rtk, timeout_usec, false, 0, true);
}

/*
 * The last start was warm and ended in a firmware crash before any IOP power report, with no
 * buffer granted by this start: nothing of this session is lost if the IOP is reset.
 */
bool rtkit_crashed_in_warm_start(const rtkit_dev_t *rtk)
{
    return rtk->crashed && rtk->inherited && !rtk->iop_power_reported &&
           !rtkit_has_owned_buffers(rtk);
}

/* The last start failed because the firmware sent no HELLO: it never answered at all. */
bool rtkit_no_hello(const rtkit_dev_t *rtk)
{
    return rtk->no_hello;
}

#define RTKIT_SILENT_GRACE_US (500 * 1000)

/*
 * For a caller that would restart an IOP that went quiet: the last start got HELLO, then its IOP
 * power wait timed out with nothing at all read during it, and nothing arrives in the mailbox for
 * another 0.5 s either. The mailbox is only looked at, never read, so a late message stays queued
 * and nothing is handled (no buffer granted) on the way to a restart. Only the caller that asks
 * pays for the wait; a failed boot itself is unchanged.
 */
bool rtkit_silent_after_power_wait(rtkit_dev_t *rtk)
{
    if (!rtk->iop_wait_silent)
        return false;

    u64 timeout = timeout_calculate(RTKIT_SILENT_GRACE_US);
    while (!timeout_expired(timeout)) {
        if (rtkit_can_recv(rtk)) {
            rtkit_printf("IOP sent a message after its power wait; not silent\n");
            rtk->iop_wait_silent = false;
            return false;
        }
    }
    return !rtk->crashed;
}

u32 rtkit_get_timeout(rtkit_dev_t *rtk)
{
    return rtk->timeout_usec;
}

static bool rtkit_quiesce_ap_power(rtkit_dev_t *rtk, enum rtkit_power_state state)
{
    struct asc_message msg;

    /* AP power should always go to QUIESCED (or IDLE), otherwise rebooting doesn't work */
    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) | FIELD_PREP(MGMT_PWR_STATE, state);
    msg.msg1 = RTKIT_EP_MGMT;
    if (!asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send shutdown message\n");
        return false;
    }

    u64 timeout = timeout_calculate(rtk->timeout_usec ? rtk->timeout_usec : 1000000);
    while (rtk->ap_power != state) {
        if (timeout_expired(timeout)) {
            rtkit_printf("AP power transition timed out\n");
            return false;
        }
        struct rtkit_message rtk_msg;
        int ret = rtkit_recv(rtk, &rtk_msg);

        if (ret > 0) {
            rtkit_printf("unexpected message to non-system endpoint 0x%02x during shutdown: %lx\n",
                         rtk_msg.ep, rtk_msg.msg);
            continue;
        } else if (ret < 0) {
            rtkit_printf("IOP died during shutdown\n");
            return false;
        }
    }

    return true;
}

/* Wait for the IOP to acknowledge a power state already asked of it (0: the default wait). */
static bool rtkit_wait_iop_power(rtkit_dev_t *rtk, enum rtkit_power_state target, u32 timeout_usec)
{
    if (!timeout_usec)
        timeout_usec = rtk->timeout_usec ? rtk->timeout_usec : RTKIT_IOP_POWER_TIMEOUT;
    u64 timeout = timeout_calculate(timeout_usec);
    rtk->iop_power_late = false;
    while (rtk->iop_power != target) {
        if (timeout_expired(timeout)) {
            rtkit_printf("IOP power transition timed out\n");
            rtk->iop_power_late = true;
            return false;
        }
        struct rtkit_message rtk_msg;
        int ret = rtkit_recv(rtk, &rtk_msg);

        if (ret > 0) {
            rtkit_printf("unexpected message to non-system endpoint 0x%02x during shutdown: %lx\n",
                         rtk_msg.ep, rtk_msg.msg);
            continue;
        } else if (ret < 0) {
            rtkit_printf("IOP died during shutdown\n");
            return false;
        }
    }

    return true;
}

static bool rtkit_switch_power_state(rtkit_dev_t *rtk, enum rtkit_power_state ap,
                                     enum rtkit_power_state target, u32 timeout_usec)
{
    struct asc_message msg;

    rtk->iop_power_late = false;
    if (rtk->crashed)
        return false;

    if (!rtkit_quiesce_ap_power(rtk, ap))
        return false;

    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) | FIELD_PREP(MGMT_PWR_STATE, target);
    msg.msg1 = RTKIT_EP_MGMT;
    if (!asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send shutdown message\n");
        return false;
    }

    /*
     * The IOP finishes its own work before it acknowledges a sleep: the M1-M3 ANS completes its
     * background GC bitmap rebuild and saves its context first, which its log times at up to
     * about 0.55 s on the M2 and leaves the whole handshake as close as 0.77 s to a one second
     * limit. Allow it the same five seconds as an NVMe normal shutdown.
     */
    return rtkit_wait_iop_power(rtk, target, timeout_usec);
}

bool rtkit_quiesce_timed(rtkit_dev_t *rtk, u32 timeout_usec)
{
    return rtkit_switch_power_state(rtk, RTKIT_POWER_QUIESCED, RTKIT_POWER_QUIESCED, timeout_usec);
}

bool rtkit_quiesce(rtkit_dev_t *rtk)
{
    return rtkit_quiesce_timed(rtk, 0);
}

/* An IDLE the IOP acknowledged: the CPU stopped in its idle loop. */
static bool rtkit_idle_stop(rtkit_dev_t *rtk)
{
    /* macOS turns the receive side off once the IOP acknowledged (T6050 cp9d). */
    asc_i2a_enable(rtk->asc, false);

    u64 timeout = timeout_calculate(5000);
    while (!asc_cpu_idle(rtk->asc))
        if (timeout_expired(timeout))
            return false;
    /* Twice, each from what it reads back, as macOS does. */
    asc_cpu_stop(rtk->asc);
    asc_cpu_stop(rtk->asc);
    return true;
}

/*
 * As macOS before a sleep: AP and IOP power IDLE, then the CPU stopped in its idle loop. The IOP's
 * acknowledgement is waited for timeout_usec (0: the default five seconds).
 */
bool rtkit_idle_timed(rtkit_dev_t *rtk, u32 timeout_usec)
{
    if (!rtkit_switch_power_state(rtk, RTKIT_POWER_IDLE, RTKIT_POWER_IDLE, timeout_usec))
        return false;
    return rtkit_idle_stop(rtk);
}

bool rtkit_idle(rtkit_dev_t *rtk)
{
    return rtkit_idle_timed(rtk, 0);
}

/*
 * Whether rtkit_idle_timed() sent IDLE and only the wait for its acknowledgement ran out. False
 * when IDLE was never sent (the AP transition failed, or the mailbox refused it), the IOP crashed
 * or died, or IDLE was acknowledged and the CPU then didn't stop.
 */
bool rtkit_idle_late(rtkit_dev_t *rtk)
{
    return !rtk->crashed && rtk->iop_power_late;
}

/*
 * After rtkit_idle_late(): wait up to timeout_usec more for the IDLE already asked, without asking
 * again, then stop the CPU as an acknowledged idle does. Any other failed idle isn't waited for.
 */
bool rtkit_idle_wait(rtkit_dev_t *rtk, u32 timeout_usec)
{
    if (!rtkit_idle_late(rtk) || !rtkit_wait_iop_power(rtk, RTKIT_POWER_IDLE, timeout_usec))
        return false;
    return rtkit_idle_stop(rtk);
}

/*
 * As Linux's apple_rtkit_sleep_stop(), for an IOP that loses its power next: rtkit_idle(), with the
 * mailbox served until the CPU shows that it stopped. The IOP acknowledges the idle first and
 * finishes on its own, with a message still to come perhaps. Both idles were acknowledged, so a
 * CPU that doesn't show it within 5 ms is stopped all the same.
 */
bool rtkit_idle_served(rtkit_dev_t *rtk)
{
    struct rtkit_message msg;

    if (!rtkit_switch_power_state(rtk, RTKIT_POWER_IDLE, RTKIT_POWER_IDLE, 0))
        return false;

    u64 timeout = timeout_calculate(5000);
    while (!asc_cpu_idle(rtk->asc)) {
        if (timeout_expired(timeout)) {
            rtkit_printf("idle, but not stopped: CPU status 0x%x\n", asc_cpu_status(rtk->asc));
            break;
        }
        int ret = rtkit_recv(rtk, &msg);

        if (ret < 0)
            return false;
        if (ret > 0)
            rtkit_printf("message for endpoint 0x%02x after the idle: %lx\n", msg.ep, msg.msg);
    }
    asc_i2a_enable(rtk->asc, false);
    asc_cpu_stop(rtk->asc);
    asc_cpu_stop(rtk->asc);
    return true;
}

bool rtkit_sleep(rtkit_dev_t *rtk)
{
    if (!rtkit_switch_power_state(rtk, RTKIT_POWER_QUIESCED, RTKIT_POWER_SLEEP, 0))
        return false;

    asc_cpu_stop(rtk->asc);
    return true;
}

#ifdef SPTM_VIRT
/*
 * Start a stopped IOP and wait for its HELLO without answering it: unprompted first, as after a
 * power-on, then after the INIT that a quiesced IOP waits for. The caller stops it again.
 * Returns 1 for an unprompted HELLO, 2 for one after INIT, 0 for none.
 */
int rtkit_probe_hello(asc_dev_t *asc)
{
    struct asc_message msg;
    u64 timeout;

    asc_i2a_enable(asc, true);
    asc_cpu_start(asc);
    for (int round = 1; round <= 2; round++) {
        if (round == 2) {
            msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) |
                       FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_INIT);
            msg.msg1 = RTKIT_EP_MGMT;
            if (!asc_send(asc, &msg))
                return 0;
        }
        timeout = timeout_calculate(round == 1 ? 50000 : 1000000);
        while (!timeout_expired(timeout)) {
            if (!asc_recv(asc, &msg))
                continue;
            if (msg.msg1 == RTKIT_EP_MGMT && FIELD_GET(MGMT_TYPE, msg.msg0) == MGMT_MSG_HELLO)
                return round;
            printf("rtkit: probe: message 0x%lx for EP 0x%x before HELLO\n", msg.msg0, msg.msg1);
        }
    }
    return 0;
}
#endif /* SPTM_VIRT */

static void rtkit_drain(rtkit_dev_t *rtk)
{
    struct asc_message msg;

    for (int i = 0; i < 64 && asc_recv(rtk->asc, &msg); i++)
        rtkit_printf("dropping late message 0x%02x: %lx\n", msg.msg1, msg.msg0);
}

/*
 * Stop an IOP that did not complete a power transition. Its CPU is left with RUN set and its
 * acknowledgement may still arrive, so a later owner would find a running coprocessor and stale
 * mailbox traffic instead of a fresh boot. Stop the CPU and drop what it sent, so that a reset
 * after this leaves the same state as a completed sleep.
 */
void rtkit_stop(rtkit_dev_t *rtk)
{
    rtkit_drain(rtk);
    asc_cpu_stop(rtk->asc);
    udelay(1000);
    rtkit_drain(rtk);
    rtk->crashed = true;
}

void rtkit_clean(rtkit_dev_t *rtk)
{
    if (!rtk)
        return;
    dc_cvac_range(rtk, sizeof(*rtk));
}
