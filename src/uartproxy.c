/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "uartproxy.h"
#include "adt.h"
#include "assert.h"
#include "dockchannel_uart.h"
#include "exception.h"
#include "iodev.h"
#include "memory.h"
#include "proxy.h"
#include "smp.h"
#include "string.h"
#include "types.h"
#include "usb.h"
#include "usb_cdc.h"
#include "utils.h"
#include "wdt.h"

#define REQ_SIZE 64

typedef struct {
    u32 _pad;
    u32 type;
    union {
        ProxyRequest prequest;
        struct {
            u64 addr;
            u64 size;
            u32 dchecksum;
        } mrequest;
        u64 features;
    };
    u32 checksum;
} UartRequest;

#define REPLY_SIZE 36

typedef struct {
    u32 type;
    s32 status;
    union {
        ProxyReply preply;
        struct {
            u32 dchecksum;
        } mreply;
        struct uartproxy_msg_start start;
        u64 features;
    };
    u32 checksum;
    u32 _dummy; // Not transferred
} UartReply;

typedef struct {
    u32 type;
    u16 len;
    u16 event_type;
} UartEventHdr;

static_assert(sizeof(UartReply) == (REPLY_SIZE + 4), "Invalid UartReply size");

#define REQ_NOP      0x00AA55FF
#define REQ_PROXY    0x01AA55FF
#define REQ_MEMREAD  0x02AA55FF
#define REQ_MEMWRITE 0x03AA55FF
#define REQ_BOOT     0x04AA55FF
#define REQ_EVENT    0x05AA55FF

#define ST_OK      0
#define ST_BADCMD  -1
#define ST_INVAL   -2
#define ST_XFRERR  -3
#define ST_CSUMERR -4

#define PROXY_FEAT_DISABLE_DATA_CSUMS 0x01
#define PROXY_FEAT_ALL                (PROXY_FEAT_DISABLE_DATA_CSUMS)

static u32 iodev_proxy_buffer[IODEV_MAX];
static iodev_id_t presynced_iodev = IODEV_MAX;

static bool uartproxy_sync_iodev(iodev_id_t iodev)
{
    if (!(iodev_get_usage(iodev) & USAGE_UARTPROXY))
        return false;
    iodev_handle_events(iodev);
    for (unsigned int bytes = 0; bytes < 256 && iodev_can_read(iodev) > 0; bytes++) {
        u8 byte;
        if (iodev_read(iodev, &byte, 1) != 1)
            break;
        iodev_proxy_buffer[iodev] = (iodev_proxy_buffer[iodev] >> 8) | ((u32)byte << 24);
        if ((iodev_proxy_buffer[iodev] & 0xffffff) == 0xAA55FF)
            return true;
    }
    return false;
}

enum stage1_proxy_result uartproxy_wait_stage1(unsigned int timeout_ms)
{
    struct stage1_proxy_window window;
    stage1_proxy_window_init(&window, timeout_ms);
    bool schedule_failed = false;
    if (chip_id == T8140) {
        schedule_failed = usb_cdc_schedule(1000, 0, BIT(1) | BIT(2));
#ifdef DEBUGUSB_PROXY
    } else if (usb_cdc_t6040_usb2() && dockchannel_uart_host_seen()) {
        /*
         * T6040 with the inherited DockChannel (KIS) carrier: that carrier is the window's
         * transport. A generic gadget here would own USB0, and the explicit USB2 CDC handoff
         * (usb_cdc_link_start()) refuses while it does. Window boots without that carrier keep
         * the generic gadget. The carrier check exists in DEBUGUSB_PROXY builds only.
         */
    } else if (usb_cdc_deferred_usb2() && dockchannel_uart_host_seen()) {
        /* Keep the inherited DockChannel (KIS) carrier on T6050 when a DebugUSB host is seen. */
#endif
    } else {
        usb_init();
        usb_iodev_init();
    }
    u64 start = ticks_to_msecs(get_ticks());

    while (true) {
        usb_cdc_poll();
        u64 now = ticks_to_msecs(get_ticks());
        u64 elapsed = now - start;
        bool carrier_owned = usb_cdc_owns_carrier();
        iodev_id_t usb_port = IODEV_MAX;
        for (iodev_id_t i = IODEV_USB0; i < IODEV_USB0 + USB_IODEV_COUNT; i++) {
            if (uartproxy_sync_iodev(i)) {
                usb_port = i;
                break;
            }
        }
        bool cdc_sync = usb_port != IODEV_MAX;
        iodev_id_t serial_port = IODEV_MAX;
        for (iodev_id_t i = 0; i < IODEV_MAX; i++) {
            if (i >= IODEV_USB0 && i < IODEV_USB0 + USB_IODEV_COUNT)
                continue;
            if (carrier_owned && i == IODEV_DOCKCHANNEL_UART)
                continue;
            if (uartproxy_sync_iodev(i)) {
                serial_port = i;
                break;
            }
        }
        bool kis_sync = serial_port != IODEV_MAX;
        enum stage1_proxy_result result = stage1_proxy_window_step(
            &window, elapsed > 0xffffffffu ? 0xffffffffu : elapsed,
            chip_id != T8140 || usb_cdc_ready(), schedule_failed || usb_cdc_failed(), carrier_owned,
            cdc_sync, kis_sync);

        if (result == STAGE1_PROXY_CDC) {
            presynced_iodev = usb_port;
            wdt_host_attached();
            return result;
        }
        if (result == STAGE1_PROXY_KIS) {
            if (chip_id == T8140 && !schedule_failed && usb_cdc_cancel())
                return STAGE1_PROXY_CDC_FAILED;
            presynced_iodev = serial_port;
            wdt_host_attached();
            return result;
        }
        if (result != STAGE1_PROXY_WAIT)
            return result;
        mdelay(1);
    }
}

/*
 * A bounded wait for a host on any proxy iodev, for a stage that would otherwise stop in the proxy
 * with nobody to drive it (proxy_fallback.c). A host's sync word ends it early, and the proxy then
 * runs presynced on that iodev.
 */
bool uartproxy_wait_host(unsigned int timeout_ms)
{
    u64 start = ticks_to_msecs(get_ticks());

    while (ticks_to_msecs(get_ticks()) - start < timeout_ms) {
        usb_cdc_poll();
        for (iodev_id_t i = 0; i < IODEV_MAX; i++) {
            if (i == IODEV_DOCKCHANNEL_UART && usb_cdc_owns_carrier())
                continue;
            if (uartproxy_sync_iodev(i)) {
                presynced_iodev = i;
                wdt_host_attached();
                return true;
            }
        }
        mdelay(1);
    }
    return false;
}

int uartproxy_run_presynced(void)
{
    if (presynced_iodev == IODEV_MAX)
        return -1;
    return uartproxy_run(NULL);
}

#define CHECKSUM_INIT     0xDEADBEEF
#define CHECKSUM_FINAL    0xADDEDBAD
#define CHECKSUM_SENTINEL 0xD0DECADE
#define DATA_END_SENTINEL 0xB0CACC10

static bool disable_data_csums = false;

// I just totally pulled this out of my arse
// Noinline so that this can be bailed out by exc_guard = EXC_RETURN
// We assume this function does not use the stack
static u32 __attribute__((noinline)) checksum_block(void *start, u32 length, u32 init)
{
    u32 sum = init;
    u8 *d = (u8 *)start;

    while (length--) {
        sum *= 31337;
        sum += (*d++) ^ 0x5A;
    }
    return sum;
}

static inline u32 checksum_start(void *start, u32 length)
{
    return checksum_block(start, length, CHECKSUM_INIT);
}

static inline u32 checksum_add(void *start, u32 length, u32 sum)
{
    return checksum_block(start, length, sum);
}

static inline u32 checksum_finish(u32 sum)
{
    return sum ^ CHECKSUM_FINAL;
}

static inline u32 checksum(void *start, u32 length)
{
    return checksum_finish(checksum_start(start, length));
}

static u64 data_checksum(void *start, u32 length)
{
    if (disable_data_csums) {
        return CHECKSUM_SENTINEL;
    }

    return checksum(start, length);
}

iodev_id_t uartproxy_iodev;

/* These requests write caller-selected memory. Take ownership without comparing
 * virtual addresses: aliases, cache-line zeroing and strided output can all
 * touch bytes outside a simple destination interval. */
static int proxy_request_write_lease(const ProxyRequest *request)
{
    u64 op = request->opcode;
    if ((op >= P_WRITE64 && op <= P_WRITE8) || (op >= P_SET64 && op <= P_WRITEREAD8) ||
        (op >= P_MEMCPY64 && op <= P_MEMSET8))
        return adt_proxy_write_begin();

    switch (op) {
        /* These can wait for or inspect a pending CPU without touching ADT bytes. */
        case P_NOP:
        case P_EXIT:
        case P_GET_CHIPID:
        case P_GET_BOOTARGS:
        case P_GET_BASE:
        case P_GET_CPU_FEATURES:
        case P_READ64:
        case P_READ32:
        case P_READ16:
        case P_READ8:
        case P_IODEV_WHOAMI:
        case P_MCC_GET_CARVEOUTS:
        case P_DISPLAY_IS_EXTERNAL:
        case P_HV_PT_WALK:
        case P_SMP_WAIT:
        case P_SMP_IS_ALIVE:
            return ADT_PROXY_NONE;
        case P_HV_EXIT_CPU:
            /* Recovery must remain usable while a guest CPU is completing. */
            return request->args[0] == (u64)-1 || request->args[0] < MAX_CPUS ? ADT_PROXY_NONE
                                                                              : ADT_PROXY_BUSY;
        /* Local callbacks run synchronously on this CPU: allow ADT reads once
         * no concurrent writer is pending, while excluding other CPUs and still
         * tracking any SMP workers the callback may launch. */
        case P_CALL:
        case P_EL0_CALL:
        case P_EL1_CALL:
        case P_EL3_CALL:
        case P_GL1_CALL:
        case P_GL2_CALL:
            return adt_proxy_call_begin(smp_has_pending_calls);
        case P_SMP_CALL:
        case P_SMP_CALL_SYNC:
        case P_SMP_CALL_EL0:
        case P_SMP_CALL_EL0_SYNC:
        case P_SMP_CALL_EL1:
        case P_SMP_CALL_EL1_SYNC:
        case P_HV_START_SECONDARY:
            return adt_proxy_submit_begin();
        case P_HV_START:
            return adt_proxy_guest_begin();
        case P_GET_SIMD_STATE:
        case P_DC_ZVA:
        case P_XZDEC:
        case P_GZDEC:
        case P_IODEV_SET_USAGE:
        case P_IODEV_READ:
        case P_HV_TRANSLATE:
        case P_FB_UNBLIT:
        case P_READ_GIGALOCKER:
            return adt_proxy_write_begin();
        case P_NVME_READ:
        case P_DART_MAP:
            return adt_proxy_write_begin();
    }

    /* Boot services and tunables read the ADT while running. Reserve their
     * whole dispatch and allow synchronous ADT borrows on this CPU. New
     * opcodes automatically take the same reservation. */
    return adt_proxy_dispatch_begin();
}

static bool proxy_request_tracks_smp(u64 op)
{
    switch (op) {
        case P_CALL:
        case P_EL0_CALL:
        case P_EL1_CALL:
        case P_EL3_CALL:
        case P_GL1_CALL:
        case P_GL2_CALL:
        case P_HV_START:
            return true;
        default:
            return false;
    }
}

int uartproxy_run(struct uartproxy_msg_start *start)
{
    int ret;
    int running = 1;
    size_t bytes;
    u64 checksum_val;
    u64 enabled_features = 0;
    /* With the MMU off, ADT proxy counters use a plain load and store: boot CPU only.
     * Return directly without printf(): console locking checks SCTLR_M alone and can
     * spin indefinitely on console_lock when M=1, C=0. */
    if (!mmu_coherent() && !is_boot_cpu())
        return -1;
    if (!adt_index_proxy_enter()) {
        printf("Proxy: ADT traversal active, refusing concurrent session.\n");
        return -1;
    }

    bool use_presynced = !start && presynced_iodev < IODEV_MAX;
    iodev_id_t iodev = use_presynced ? presynced_iodev : IODEV_MAX;
    presynced_iodev = IODEV_MAX;

    UartRequest request;
    UartReply reply = {REQ_BOOT};
    if (!start) {
        // Startup notification only goes out via UART and Dockchannel UART
        reply.checksum = checksum(&reply, REPLY_SIZE - 4);
        iodev_write(IODEV_UART, &reply, REPLY_SIZE);
        if (!usb_cdc_owns_carrier())
            iodev_write_atomic(IODEV_DOCKCHANNEL_UART, &reply, REPLY_SIZE);
    } else {
        // Exceptions / hooks keep the current iodev
        iodev = uartproxy_iodev;
        reply.start = *start;
        reply.checksum = checksum(&reply, REPLY_SIZE - 4);
        iodev_write(iodev, &reply, REPLY_SIZE);
    }

    while (running) {
        usb_cdc_poll();
        if (!start) {
            // A bounded host window may already have consumed the sync word.
            if (use_presynced) {
                use_presynced = false;
            } else
                for (iodev = 0; iodev < IODEV_MAX;) {
                    if (iodev == 0)
                        usb_cdc_poll();
                    u8 b;
                    if (iodev == IODEV_DOCKCHANNEL_UART && usb_cdc_owns_carrier()) {
                        iodev++;
                        continue;
                    }
                    if ((iodev_get_usage(iodev) & USAGE_UARTPROXY)) {
                        iodev_handle_events(iodev);
                        if (iodev_can_read(iodev) && iodev_read(iodev, &b, 1) == 1) {
                            iodev_proxy_buffer[iodev] >>= 8;
                            iodev_proxy_buffer[iodev] |= b << 24;
                            if ((iodev_proxy_buffer[iodev] & 0xffffff) == 0xAA55FF)
                                break;
                        }
                    }
                    iodev++;
                    if (iodev == IODEV_MAX)
                        iodev = 0;
                }
        } else {
            // Stick to the current iodev for exceptions
            do {
                u8 b;
                iodev_handle_events(iodev);
                if (iodev_read(iodev, &b, 1) != 1) {
                    printf("Proxy: iodev read failed, exiting.\n");
                    ret = -1;
                    goto out;
                }
                iodev_proxy_buffer[iodev] >>= 8;
                iodev_proxy_buffer[iodev] |= b << 24;
            } while ((iodev_proxy_buffer[iodev] & 0xffffff) != 0xAA55FF);
        }

        memset(&request, 0, sizeof(request));
        request.type = iodev_proxy_buffer[iodev];
        bytes = iodev_read(iodev, (&request.type) + 1, REQ_SIZE - 4);
        if (bytes != REQ_SIZE - 4)
            continue;

        if (checksum(&(request.type), REQ_SIZE - 4) != request.checksum) {
            memset(&reply, 0, sizeof(reply));
            reply.type = request.type;
            reply.status = ST_CSUMERR;
            reply.checksum = checksum(&reply, REPLY_SIZE - 4);
            iodev_write(iodev, &reply, REPLY_SIZE);
            continue;
        }

        memset(&reply, 0, sizeof(reply));
        reply.type = request.type;
        reply.status = ST_OK;
        wdt_host_attached();

        uartproxy_iodev = iodev;

        int adt_write = ADT_PROXY_NONE;
        switch (request.type) {
            case REQ_NOP:
                enabled_features = request.features & PROXY_FEAT_ALL;
                if (iodev == IODEV_UART || iodev == IODEV_DOCKCHANNEL_UART) {
                    // Don't allow disabling checksums on UART or Dockchannel UART
                    enabled_features &= ~PROXY_FEAT_DISABLE_DATA_CSUMS;
                }

                disable_data_csums = enabled_features & PROXY_FEAT_DISABLE_DATA_CSUMS;
                reply.features = enabled_features;
                break;
            case REQ_PROXY:
                adt_write = proxy_request_write_lease(&request.prequest);
                if (adt_write < 0 ||
                    (request.prequest.opcode == P_NVME_READ &&
                     !adt_proxy_dma_allowed(request.prequest.args[2], SZ_4K)) ||
                    (request.prequest.opcode == P_DART_MAP &&
                     !adt_proxy_dma_allowed(request.prequest.args[2], request.prequest.args[3]))) {
                    reply.preply.opcode = request.prequest.opcode;
                    reply.preply.status = S_ERROR;
                    break;
                }
                ret = proxy_process(&request.prequest, &reply.preply);
                /* Even a timeout can leave a submitted callback running. */
                if (adt_write == ADT_PROXY_SUBMIT ||
                    proxy_request_tracks_smp(request.prequest.opcode))
                    adt_proxy_track_smp(smp_has_pending_calls);
                if (ret != 0)
                    running = 0;
                if (ret < 0)
                    printf("Proxy req error: %d\n", ret);
                break;
            case REQ_MEMREAD:
                if (request.mrequest.size == 0)
                    break;
                exc_count = 0;
                exc_guard = GUARD_RETURN;
                checksum_val = data_checksum((void *)request.mrequest.addr, request.mrequest.size);
                exc_guard = GUARD_OFF;
                if (exc_count)
                    reply.status = ST_XFRERR;
                reply.mreply.dchecksum = checksum_val;
                break;
            case REQ_MEMWRITE:
                adt_write = request.mrequest.size ? adt_proxy_write_begin() : 0;
                if (adt_write < 0) {
                    reply.status = ST_XFRERR;
                    break;
                }
                exc_count = 0;
                exc_guard = GUARD_SKIP;
                if (request.mrequest.size != 0) {
                    // Probe for exception guard
                    // We can't do the whole buffer easily, because we'd drop UART data
                    write8(request.mrequest.addr, 0);
                    write8(request.mrequest.addr + request.mrequest.size - 1, 0);
                }
                exc_guard = GUARD_OFF;
                if (exc_count) {
                    reply.status = ST_XFRERR;
                    break;
                }
                bytes = iodev_read(iodev, (void *)request.mrequest.addr, request.mrequest.size);
                if (bytes != request.mrequest.size) {
                    reply.status = ST_XFRERR;
                    break;
                }
                checksum_val = data_checksum((void *)request.mrequest.addr, request.mrequest.size);
                reply.mreply.dchecksum = checksum_val;
                if (reply.mreply.dchecksum != request.mrequest.dchecksum) {
                    reply.status = ST_XFRERR;
                    break;
                }
                if (disable_data_csums) {
                    // Check the sentinel that should be present after the data
                    u32 sentinel = 0;
                    bytes = iodev_read(iodev, &sentinel, sizeof(sentinel));
                    if (bytes != sizeof(sentinel) || sentinel != DATA_END_SENTINEL) {
                        reply.status = ST_XFRERR;
                        break;
                    }
                }
                break;
            default:
                reply.status = ST_BADCMD;
                break;
        }
        if (adt_write == ADT_PROXY_WRITE)
            adt_proxy_memwrite_end();
        else if (adt_write == ADT_PROXY_SUBMIT)
            adt_proxy_submit_end();
        else if (adt_write == ADT_PROXY_GUEST_SERVICE)
            adt_proxy_guest_resume();
        else if (adt_write == ADT_PROXY_DISPATCH)
            adt_proxy_dispatch_end();
        sysop("dsb sy");
        sysop("isb");
        reply.checksum = checksum(&reply, REPLY_SIZE - 4);
        iodev_lock(uartproxy_iodev);
        iodev_queue(iodev, &reply, REPLY_SIZE);

        if ((request.type == REQ_MEMREAD) && (reply.status == ST_OK)) {
            iodev_queue(iodev, (void *)request.mrequest.addr, request.mrequest.size);

            if (disable_data_csums) {
                // Since there is no checksum, put a sentinel after the data so the receiver
                // can check that no packets were lost.
                u32 sentinel = DATA_END_SENTINEL;

                iodev_queue(iodev, &sentinel, sizeof(sentinel));
            }
        }

        iodev_unlock(uartproxy_iodev);
        // Flush all queued data
        iodev_write(iodev, NULL, 0);
        iodev_flush(iodev);
    }

out:
    adt_index_proxy_exit();
    return ret;
}

void uartproxy_send_event(u16 event_type, void *data, u16 length)
{
    UartEventHdr hdr;
    u32 csum;

    hdr.type = REQ_EVENT;
    hdr.len = length;
    hdr.event_type = event_type;

    if (disable_data_csums) {
        csum = CHECKSUM_SENTINEL;
    } else {
        csum = checksum_start(&hdr, sizeof(UartEventHdr));
        csum = checksum_finish(checksum_add(data, length, csum));
    }
    iodev_lock(uartproxy_iodev);
    iodev_queue(uartproxy_iodev, &hdr, sizeof(UartEventHdr));
    iodev_queue(uartproxy_iodev, data, length);
    iodev_write(uartproxy_iodev, &csum, sizeof(csum));
    iodev_unlock(uartproxy_iodev);
}

#ifdef AURA_WINDOWS
bool uartproxy_try_send_event(u16 event_type, const void *data, u16 length)
{
    /* A serial batch is at most 128 bytes plus its 20-byte ABI header. */
    u8 frame[sizeof(UartEventHdr) + 148 + sizeof(u32)];
    if (length > 148)
        return false;
    UartEventHdr hdr = {.type = REQ_EVENT, .len = length, .event_type = event_type};
    memcpy(frame, &hdr, sizeof(hdr));
    memcpy(frame + sizeof(hdr), data, length);
    u32 sum = disable_data_csums ? CHECKSUM_SENTINEL : checksum(frame, sizeof(hdr) + length);
    memcpy(frame + sizeof(hdr) + length, &sum, sizeof(sum));
    size_t total = sizeof(hdr) + length + sizeof(sum);
    return iodev_try_write_atomic(uartproxy_iodev, frame, total) == (ssize_t)total;
}
#endif
