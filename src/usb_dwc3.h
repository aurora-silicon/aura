/* SPDX-License-Identifier: MIT */

#ifndef USB_DWC3_H
#define USB_DWC3_H

#include "../build/build_cfg.h"

#include "dart.h"
#include "types.h"

typedef struct dwc3_dev dwc3_dev_t;

typedef enum _cdc_acm_pipe_id_t {
    CDC_ACM_PIPE_0,
    CDC_ACM_PIPE_1,
    CDC_ACM_PIPE_MAX
} cdc_acm_pipe_id_t;

dwc3_dev_t *usb_dwc3_init(uintptr_t regs, dart_dev_t *dart);
/*
 * USB2 (high-speed engine) only: advertise full speed instead of high speed on the next
 * usb_dwc3_init(). Hosts or hubs limited to 12 Mb/s get the same CDC device either way; the
 * bulk endpoints follow the speed the host actually connected at.
 */
extern bool usb_dwc3_usb2_full_speed;
dwc3_dev_t *usb_dwc3_init_mode(uintptr_t regs, dart_dev_t *dart, bool superspeed);
/* False when the controller may still reach its DMA buffers; they are then retained. */
bool usb_dwc3_shutdown(dwc3_dev_t *dev);

/*
 * Memory a DWC3 that could not be stopped may still reach (its buffers and
 * its DART's tables). It stays allocated, and the handoff reserves it.
 */
struct usb_dwc3_dma_range {
    u64 base;
    u64 size;
};
#define USB_DWC3_RETAINED_MAX 32
bool usb_dwc3_retain_dma(u64 base, u64 size);
bool usb_dwc3_retain_dart(dart_dev_t *dart);
/* The retained ranges; *overflow is set when some could not be recorded. */
size_t usb_dwc3_retained(const struct usb_dwc3_dma_range **ranges, bool *overflow);

void usb_dwc3_handle_events(dwc3_dev_t *dev);

ssize_t usb_dwc3_can_read(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe);
bool usb_dwc3_can_write(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe);

u8 usb_dwc3_getbyte(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe);
void usb_dwc3_putbyte(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe, u8 byte);

size_t usb_dwc3_read(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe, void *buf, size_t count);
size_t usb_dwc3_write(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe, const void *buf, size_t count);
size_t usb_dwc3_queue(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe, const void *buf, size_t count);
void usb_dwc3_flush(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe);

#ifdef AURA_WINDOWS
/* Secondary debug FIFO only. Capacity -1 means disconnected (discard/ready).
 * Enqueue is all-or-none and never waits for the host. Poll starts transfers. */
ssize_t usb_dwc3_vuart_capacity(dwc3_dev_t *dev);
size_t usb_dwc3_vuart_write(dwc3_dev_t *dev, const void *buf, size_t count);
void usb_dwc3_vuart_poll(dwc3_dev_t *dev);
/*
 * G5b C-3: the proxy console's write without waiting (pipe 0 as the console iodev's
 * write_nonblocking): what fits in the device-to-host ring now, then a bulk-in start.  Returns the
 * bytes taken (0 when the ring is full or the pipe is not up).  The proxy protocol keeps
 * usb_dwc3_write().
 */
size_t usb_dwc3_console_write(dwc3_dev_t *dev, cdc_acm_pipe_id_t pipe, const void *buf,
                              size_t count);

#define USB_DWC3_PROXY_CTL_REATTACH           1ULL
#define USB_DWC3_PROXY_CTL_REATTACH_IF_UNSEEN 2ULL
#define USB_DWC3_PROXY_CTL_DETACH             3ULL
#define USB_DWC3_PROXY_CTL_PAUSE              4ULL
void usb_dwc3_proxy_ctl(dwc3_dev_t *dev, u64 action);
#endif

#endif
