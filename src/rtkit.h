/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef RTKIT_H
#define RTKIT_H

#include "../build/build_cfg.h"

#include "asc.h"
#include "dart.h"
#include "iova.h"
#include "sart.h"
#include "types.h"

typedef struct rtkit_dev rtkit_dev_t;

struct rtkit_message {
    u8 ep;
    u64 msg;
};

struct rtkit_buffer {
    void *bfr;
    u64 dva;
    size_t sz;
    bool owned;
#ifdef AURA_WINDOWS
    bool pooled;
#endif
};

/*
 * What a later owner needs to adopt an RTKit session left running: the protocol version the
 * session runs, the whole endpoint map the IOP announced (word i covers endpoints 32 * i to
 * 32 * i + 31) and the system buffers given to it, each as the IOP addresses it and where it is.
 */
#define RTKIT_LIVE_MAX_BUFFERS 4

#define RTKIT_LIVE_BUFFER_OWNED BIT(0) /* the loader allocated it (in its retained heap) */

struct rtkit_live_buffer {
    u32 ep;
    u32 flags;
    u64 iova;
    u64 phys;
    u64 size;
};

struct rtkit_live_state {
    u32 version;
    u32 epmap[8];
    u32 n_buffers;
    struct rtkit_live_buffer buffers[RTKIT_LIVE_MAX_BUFFERS];
};

bool rtkit_get_live_state(rtkit_dev_t *rtk, struct rtkit_live_state *st);

rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *asc, dart_dev_t *dart,
                        iova_domain_t *dart_iovad, sart_dev_t *sart, bool sram);
bool rtkit_quiesce(rtkit_dev_t *rtk);
bool rtkit_quiesce_timed(rtkit_dev_t *rtk, u32 timeout_usec);
bool rtkit_sleep(rtkit_dev_t *rtk);
bool rtkit_idle(rtkit_dev_t *rtk);
bool rtkit_idle_served(rtkit_dev_t *rtk);
bool rtkit_idle_timed(rtkit_dev_t *rtk, u32 timeout_usec);
bool rtkit_idle_late(rtkit_dev_t *rtk);
bool rtkit_idle_wait(rtkit_dev_t *rtk, u32 timeout_usec);
int rtkit_probe_hello(asc_dev_t *asc);
bool rtkit_boot_warm(rtkit_dev_t *rtk, u32 last_mask);
void rtkit_stop(rtkit_dev_t *rtk);
void rtkit_free(rtkit_dev_t *rtk);
bool rtkit_has_owned_buffers(const rtkit_dev_t *rtk);

bool rtkit_start_ep(rtkit_dev_t *rtk, u8 ep);
/* Whether the IOP announced endpoint @ep in its endpoint map. */
bool rtkit_has_endpoint(rtkit_dev_t *rtk, u32 ep);

/*
 * Copy @size bytes between @buffer and the IOP's buffer at @dva, which the IOP named in a
 * message: to the IOP when @to_iop. Every page of the span must be mapped in the session's DART
 * and land in RAM; nothing is mapped for it. With a NULL @buffer only that check is made.
 */
bool rtkit_access_remote(rtkit_dev_t *rtk, u64 dva, void *buffer, size_t size, bool to_iop);

bool rtkit_boot(rtkit_dev_t *rtk);
bool rtkit_boot_bounded(rtkit_dev_t *rtk, u32 iop_timeout_usec);
bool rtkit_boot_or_adopt(rtkit_dev_t *rtk, bool *adopted);
bool rtkit_boot_or_adopt_timed(rtkit_dev_t *rtk, u32 timeout_usec, bool *adopted);
bool rtkit_adopt_running_timed(rtkit_dev_t *rtk, u32 timeout_usec);
bool rtkit_boot_timed(rtkit_dev_t *rtk, u32 timeout_usec);
bool rtkit_no_hello(const rtkit_dev_t *rtk);
bool rtkit_crashed_in_warm_start(const rtkit_dev_t *rtk);
bool rtkit_silent_after_power_wait(rtkit_dev_t *rtk);
u32 rtkit_get_timeout(rtkit_dev_t *rtk);

bool rtkit_can_recv(rtkit_dev_t *rtk);

int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg);
bool rtkit_send(rtkit_dev_t *rtk, const struct rtkit_message *msg);

bool rtkit_map(rtkit_dev_t *rtk, void *phys, size_t sz, u64 *dva);
bool rtkit_unmap(rtkit_dev_t *rtk, u64 dva, size_t sz);

bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz);
bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr);

#ifdef AURA_WINDOWS
enum rtkit_rejection_reason {
    RTKIT_REJECT_NONE,
    RTKIT_REJECT_ENDPOINT_RANGE,
    RTKIT_REJECT_SYSTEM_ENDPOINT,
    RTKIT_REJECT_MESSAGE,
    RTKIT_REJECT_CRASH,
};

struct rtkit_rejection {
    enum rtkit_rejection_reason reason;
    u64 msg0, msg1;
};

struct rtkit_notification_counts {
    u64 app, debug, oslog_notifications;
    u64 presets_replaced; /* premapped pool: preset buffer addresses answered with a pool DVA */
    u64 idle_notify;      /* management IDLE_NOTIFY, after an AP idle */
};

/* Explicit pre-boot mode. Caller owns/stops the IOP before releasing storage. */
bool rtkit_set_phys_window(rtkit_dev_t *rtk, u64 base, size_t size);
/* Pre-mapped physical __OS_LOG carveout (e.g. live DCP 14.7/27.2) without windows_mode. */
bool rtkit_set_oslog_phys(rtkit_dev_t *rtk, u64 base, size_t size);
bool rtkit_is_crashed(const rtkit_dev_t *rtk);
bool rtkit_boot_or_wake_timed(rtkit_dev_t *rtk, u32 self_ack_usec, u32 timeout_usec);
void rtkit_get_boot_diag(const rtkit_dev_t *rtk, u16 *sub_out, u32 *detail_out);
bool rtkit_set_buffer_pool(rtkit_dev_t *rtk, u64 base, size_t size);
bool rtkit_set_early_ap_power(rtkit_dev_t *rtk, bool enable);
/* Single ASC owner; returns handled count, or a latched failure. Never waits. */
int rtkit_service_quiet(rtkit_dev_t *rtk, int max_msgs);
/*
 * I1 (hv_mtp_t8152.c): a pool whose DVAs the caller already mapped (the T8152 MTP's dart-sbr
 * stream 4 is 3-level, which dart_map() does not handle).  Pool-only: no DART, no physical
 * window, so a buffer (or oslog) request with a preset address is answered as our Linux
 * driver answers it: the preset is ignored, a pool slice is granted and its DVA replied
 * (counted in presets_replaced).
 */
bool rtkit_set_buffer_pool_premapped(rtkit_dev_t *rtk, u64 base, u64 dva, size_t size);
/* Messages for endpoints >= 0x20 go to `fn` (still counted) instead of being dropped. */
typedef void (*rtkit_app_handler_t)(void *ctx, u8 ep, u64 msg);
bool rtkit_set_app_handler(rtkit_dev_t *rtk, rtkit_app_handler_t fn, void *ctx);
/* One message, never waiting: false when the mailbox has no free slot or service failed. */
bool rtkit_send_quiet(rtkit_dev_t *rtk, u8 ep, u64 msg);
/*
 * The AP power notice, idle or on, sent as rtkit_send_quiet() does: by the service's owner only,
 * never waiting.  Its answer is taken by rtkit_service_quiet(); rtkit_get_ap_power() gives the
 * number taken so far and the state the last one gave (hv_s2r_mtp.h).
 */
bool rtkit_send_ap_power_quiet(rtkit_dev_t *rtk, bool on);
void rtkit_get_ap_power(const rtkit_dev_t *rtk, u32 *answers, u32 *state);
/* Sole owner, after service returns; copies metadata only, never reads MMIO. */
bool rtkit_get_first_rejection(const rtkit_dev_t *rtk, struct rtkit_rejection *out);
bool rtkit_get_notification_counts(const rtkit_dev_t *rtk, struct rtkit_notification_counts *out);
void rtkit_clean(rtkit_dev_t *rtk);
#endif

#endif
