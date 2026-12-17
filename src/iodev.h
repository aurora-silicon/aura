/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef IODEV_H
#define IODEV_H

#include "types.h"
#include "utils.h"

#define USB_IODEV_COUNT 8

// enum must be kept in sync with IODEV in proxyclient/aura/proxy.py
typedef enum _iodev_id_t {
    IODEV_UART,
    IODEV_DOCKCHANNEL_UART,
    IODEV_FB,
    IODEV_USB_VUART,
    IODEV_USB0,
    IODEV_MAX = IODEV_USB0 + USB_IODEV_COUNT,
    IODEV_LOG = IODEV_MAX, // hidden log buffer iodev
    IODEV_NUM,
} iodev_id_t;

typedef enum _iodev_usage_t {
    USAGE_CONSOLE = BIT(0),
    USAGE_UARTPROXY = BIT(1),
} iodev_usage_t;

struct iodev_ops {
    ssize_t (*can_read)(void *opaque);
    bool (*can_write)(void *opaque);
    ssize_t (*read)(void *opaque, void *buf, size_t length);
    ssize_t (*write)(void *opaque, const void *buf, size_t length);
    ssize_t (*write_nonblocking)(void *opaque, const void *buf, size_t length);
    ssize_t (*write_atomic)(void *opaque, const void *buf, size_t length);
    ssize_t (*queue)(void *opaque, const void *buf, size_t length);
    void (*flush)(void *opaque);
    void (*handle_events)(void *opaque);
};

struct iodev {
    const struct iodev_ops *ops;

    spinlock_t lock;
    iodev_usage_t usage;
    void *opaque;
    /* Drives a console's controller: accessors hold console_lock too (iodev.c, G6 r3). */
    bool console_controller;
};

void iodev_register_device(iodev_id_t id, struct iodev *dev);
struct iodev *iodev_unregister_device(iodev_id_t id);

ssize_t iodev_can_read(iodev_id_t id);
bool iodev_can_write(iodev_id_t id);
ssize_t iodev_read(iodev_id_t id, void *buf, size_t length);
ssize_t iodev_write(iodev_id_t id, const void *buf, size_t length);
ssize_t iodev_write_nonblocking(iodev_id_t id, const void *buf, size_t length);
ssize_t iodev_write_atomic(iodev_id_t id, const void *buf, size_t length);
bool iodev_has_atomic_write(iodev_id_t id);
ssize_t iodev_try_write_atomic(iodev_id_t id, const void *buf, size_t length);
ssize_t iodev_queue(iodev_id_t id, const void *buf, size_t length);
void iodev_flush(iodev_id_t id);
void iodev_handle_events(iodev_id_t id);
void iodev_lock(iodev_id_t id);
void iodev_unlock(iodev_id_t id);

void iodev_console_write(const void *buf, size_t length);
#ifndef STAGE1
size_t iodev_console_snapshot(char *dst, size_t max_len);
#endif
#ifdef SPTM_VIRT
void iodev_console_enter_nolock(void);
void iodev_console_leave_nolock(void);
#endif
void iodev_console_rewind(iodev_id_t id);
void iodev_console_kick(void);
void iodev_console_flush(void);

/* G5b C-3: per-device console accounting (see iodev.c). */
struct iodev_console_stats {
    u64 dropped;          /* bytes overwritten in con_buf before this device took them */
    u64 stalls;           /* periods with a backlog */
    u64 longest_stall_us; /* the longest finished one */
    u64 stalled_now_us;   /* the current one, 0 when none */
    u64 longest_call_us;  /* the longest single console write to this device */
};
void iodev_console_stats(iodev_id_t id, struct iodev_console_stats *st);
/*
 * Until ms from now (0: off), console writes that a device cannot take poll it and retry instead
 * of leaving a backlog: for the few lines that must reach the host (the fatal report, the guest
 * exit).  The caller turns it off again; the deadline bounds it either way.
 */
void iodev_console_must_deliver(u32 ms);

iodev_usage_t iodev_get_usage(iodev_id_t id);
void iodev_set_usage(iodev_id_t id, iodev_usage_t usage);
void *iodev_get_opaque(iodev_id_t id);

#endif
