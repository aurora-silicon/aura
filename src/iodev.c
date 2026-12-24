/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

// #define DEBUG_IODEV

#include "../build/build_cfg.h"

#include "iodev.h"
#include "memory.h"
#ifndef STAGE1
#include "smp.h"
#endif
#include "string.h"
#include "utils.h"

#ifdef DEBUG_IODEV
#define dprintf printf
#else
#define dprintf(...)                                                                               \
    do {                                                                                           \
    } while (0)
#endif

#define CONSOLE_BUFFER_SIZE 8192

extern struct iodev iodev_uart;
extern struct iodev iodev_dockchannel_uart;
extern struct iodev iodev_fb;
#ifndef STAGE1
extern struct iodev iodev_log;
#endif
extern struct iodev iodev_usb_vuart;

/* clang-format off */
struct iodev *iodevs[IODEV_NUM] = {
    [IODEV_UART] = &iodev_uart,
    [IODEV_DOCKCHANNEL_UART] = &iodev_dockchannel_uart,
    [IODEV_FB] = &iodev_fb,
    [IODEV_USB_VUART] = &iodev_usb_vuart,
#ifndef STAGE1
    [IODEV_LOG] = &iodev_log,
#endif
};
/* clang-format on */

char con_buf[CONSOLE_BUFFER_SIZE];
size_t con_wp;
size_t con_rp[IODEV_NUM];

#ifndef STAGE1
struct console_drop {
    size_t pending;
    size_t reporting;
    size_t sent;
};

static struct console_drop con_dropped[IODEV_NUM];
#endif

void iodev_register_device(iodev_id_t id, struct iodev *dev)
{
    if (id >= IODEV_MAX)
        return;
    sysop("dmb ish"); /* a re-take registers it with other cores running (sptm_virt_s2r.c) */
    iodevs[id] = dev;
}

struct iodev *iodev_unregister_device(iodev_id_t id)
{
    if (id < IODEV_USB0 || id >= IODEV_MAX)
        return NULL;

    struct iodev *dev = iodevs[id];
    iodevs[id] = NULL;
    return dev;
}

ssize_t iodev_can_read(iodev_id_t id)
{
    if (!iodevs[id] || !iodevs[id]->ops->can_read)
        return 0;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    ssize_t ret = iodevs[id]->ops->can_read(iodevs[id]->opaque);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
    return ret;
}

bool iodev_can_write(iodev_id_t id)
{
    if (!iodevs[id] || !iodevs[id]->ops->can_write)
        return false;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    bool ret = iodevs[id]->ops->can_write(iodevs[id]->opaque);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
    return ret;
}

ssize_t iodev_read(iodev_id_t id, void *buf, size_t length)
{
    if (!iodevs[id] || !iodevs[id]->ops->read)
        return -1;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    ssize_t ret = iodevs[id]->ops->read(iodevs[id]->opaque, buf, length);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
    return ret;
}

ssize_t iodev_write(iodev_id_t id, const void *buf, size_t length)
{
    if (!iodevs[id] || !iodevs[id]->ops->write)
        return -1;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    ssize_t ret = iodevs[id]->ops->write(iodevs[id]->opaque, buf, length);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
    return ret;
}

ssize_t iodev_write_nonblocking(iodev_id_t id, const void *buf, size_t length)
{
    if (!iodevs[id] || !iodevs[id]->ops->write)
        return -1;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    ssize_t ret = iodevs[id]->ops->write_nonblocking
                      ? iodevs[id]->ops->write_nonblocking(iodevs[id]->opaque, buf, length)
                      : iodevs[id]->ops->write(iodevs[id]->opaque, buf, length);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
    return ret;
}

ssize_t iodev_write_atomic(iodev_id_t id, const void *buf, size_t length)
{
    if (!iodevs[id] || !iodevs[id]->ops->write)
        return -1;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    ssize_t ret = iodevs[id]->ops->write_atomic
                      ? iodevs[id]->ops->write_atomic(iodevs[id]->opaque, buf, length)
                      : iodevs[id]->ops->write(iodevs[id]->opaque, buf, length);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
    return ret;
}

ssize_t iodev_queue(iodev_id_t id, const void *buf, size_t length)
{
    if (!iodevs[id] || !iodevs[id]->ops->queue)
        return iodev_write(id, buf, length);

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    ssize_t ret = iodevs[id]->ops->queue(iodevs[id]->opaque, buf, length);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
    return ret;
}

void iodev_flush(iodev_id_t id)
{
    if (!iodevs[id] || !iodevs[id]->ops->flush)
        return;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
    iodevs[id]->ops->flush(iodevs[id]->opaque);
    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
}

void iodev_lock(iodev_id_t id)
{
    if (!iodevs[id])
        return;

    if (mmu_active())
        spin_lock(&iodevs[id]->lock);
}

void iodev_unlock(iodev_id_t id)
{
    if (!iodevs[id])
        return;

    if (mmu_active())
        spin_unlock(&iodevs[id]->lock);
}

int in_iodev = 0;

static DECLARE_SPINLOCK(console_lock);
#ifndef STAGE1
static int console_nolock[MAX_CPUS];

void iodev_console_enter_nolock(void)
{
    int cpu = smp_id();

    if (cpu >= 0 && cpu < MAX_CPUS)
        console_nolock[cpu]++;
}

void iodev_console_leave_nolock(void)
{
    int cpu = smp_id();

    if (cpu >= 0 && cpu < MAX_CPUS && console_nolock[cpu] > 0)
        console_nolock[cpu]--;
}
#endif

static void _iodev_console_write_helper(iodev_id_t iod, char prefix, const void *buf, size_t length)
{
    if (!length)
        return;
    if (!(iodevs[iod]->usage & USAGE_CONSOLE))
        return;

    ssize_t (*write)(void *, const void *, size_t) = iodevs[iod]->ops->write_nonblocking
                                                         ? iodevs[iod]->ops->write_nonblocking
                                                         : iodevs[iod]->ops->write;
    if (write(iodevs[iod]->opaque, &prefix, 1) == 1)
        write(iodevs[iod]->opaque, buf, length);
}

#ifndef STAGE1
/* Freeze the count once a prefix has reached the device. Further overruns
 * belong to the next note, even when the device accepts one byte per call. */
static bool console_report_drops(iodev_id_t id)
{
    struct console_drop *drop = &con_dropped[id];

    while (drop->pending || drop->reporting) {
        if (!drop->sent) {
            drop->reporting += drop->pending;
            drop->pending = 0;
        }
        char note[64];
        int n = snprintf(note, sizeof(note), "\n[console: dropped %zu bytes]\n", drop->reporting);
        if (n <= 0 || (size_t)n >= sizeof(note))
            return false;

        ssize_t ret = iodev_write_nonblocking(id, note + drop->sent, n - drop->sent);
        if (ret <= 0)
            return false;
        drop->sent += ret;
        if (drop->sent < (size_t)n)
            return false;
        drop->sent = 0;
        drop->reporting = 0;
    }
    return true;
}
#endif

void iodev_console_write(const void *buf, size_t length)
{
    bool do_lock = mmu_active();

    if (!do_lock && !is_boot_cpu()) {
        _iodev_console_write_helper(IODEV_UART, '*', buf, length);
        _iodev_console_write_helper(IODEV_DOCKCHANNEL_UART, '*', buf, length);
        return;
    }

    if (do_lock) {
#ifndef STAGE1
        int cpu = smp_id();
        if (cpu >= 0 && cpu < MAX_CPUS && console_nolock[cpu]) {
            _iodev_console_write_helper(IODEV_UART, '+', buf, length);
            _iodev_console_write_helper(IODEV_DOCKCHANNEL_UART, '+', buf, length);
            return;
        }
#endif
        spin_lock(&console_lock);
    }

    if (in_iodev) {
        _iodev_console_write_helper(IODEV_UART, '+', buf, length);
        _iodev_console_write_helper(IODEV_DOCKCHANNEL_UART, '+', buf, length);

        if (do_lock)
            spin_unlock(&console_lock);
        return;
    }
    in_iodev++;

    dprintf("  iodev_console_write() wp=%d\n", con_wp);
    for (iodev_id_t id = 0; id < IODEV_NUM; id++) {
        if (!iodevs[id])
            continue;

        if (!(iodevs[id]->usage & USAGE_CONSOLE)) {
            /* Drop buffer */
            con_rp[id] = con_wp + length;
#ifndef STAGE1
            con_dropped[id] = (struct console_drop){0};
#endif
            continue;
        }

        if (!iodev_can_write(id))
            continue;

#ifndef STAGE1
        if (con_wp > CONSOLE_BUFFER_SIZE) {
            size_t min_rp = con_wp - CONSOLE_BUFFER_SIZE;
            if (min_rp > con_rp[id]) {
                con_dropped[id].pending += min_rp - con_rp[id];
                con_rp[id] = min_rp;
            }
        }

        if (!console_report_drops(id))
            goto next_dev;
#else
        if (con_wp > CONSOLE_BUFFER_SIZE)
            con_rp[id] = max(con_wp - CONSOLE_BUFFER_SIZE, con_rp[id]);
#endif

        dprintf("  rp=%d\n", con_rp[id]);
        // Flush existing buffer to device if possible
        while (con_rp[id] < con_wp) {
            size_t buf_rp = con_rp[id] % CONSOLE_BUFFER_SIZE;
            size_t block = min(con_wp - con_rp[id], CONSOLE_BUFFER_SIZE - buf_rp);

            dprintf("  write buf %d\n", block);
            ssize_t ret = iodev_write_nonblocking(id, &con_buf[buf_rp], block);

            if (ret <= 0)
                goto next_dev;

            con_rp[id] += ret;
        }

        const u8 *p = buf;
        size_t wrote = 0;

        // Write the current buffer
        while (wrote < length) {
            ssize_t ret = iodev_write_nonblocking(id, p, length - wrote);

            if (ret <= 0)
                goto next_dev;

            con_rp[id] += ret;
            wrote += ret;
            p += ret;
        }

    next_dev:;
    }

    // Update console buffer

    if (length > CONSOLE_BUFFER_SIZE) {
        buf += (length - CONSOLE_BUFFER_SIZE);
        con_wp += (length - CONSOLE_BUFFER_SIZE);
        length = CONSOLE_BUFFER_SIZE;
    }

    while (length) {
        size_t buf_wp = con_wp % CONSOLE_BUFFER_SIZE;
        size_t block = min(length, CONSOLE_BUFFER_SIZE - buf_wp);
        memcpy(&con_buf[buf_wp], buf, block);
        buf += block;
        con_wp += block;
        length -= block;
    }

    in_iodev--;
    if (do_lock)
        spin_unlock(&console_lock);
}

void iodev_handle_events(iodev_id_t id)
{
    bool do_lock = mmu_active();

    if (do_lock)
        spin_lock(&console_lock);

    if (in_iodev) {
        if (do_lock)
            spin_unlock(&console_lock);
        return;
    }

    in_iodev++;

    if (iodevs[id]->ops->handle_events)
        iodevs[id]->ops->handle_events(iodevs[id]->opaque);

    in_iodev--;

    if (iodev_can_write(id))
        iodev_console_write(NULL, 0);

    if (do_lock)
        spin_unlock(&console_lock);
}

/* Replay retained history on one output after its contents have been lost.
 * Other outputs keep their read positions, so serial logs are not duplicated. */
void iodev_console_rewind(iodev_id_t id)
{
    if ((unsigned)id >= IODEV_NUM || !iodevs[id])
        return;

    bool do_lock = mmu_active();
    if (do_lock)
        spin_lock(&console_lock);
    con_rp[id] = con_wp > CONSOLE_BUFFER_SIZE ? con_wp - CONSOLE_BUFFER_SIZE : 0;
    if (do_lock)
        spin_unlock(&console_lock);
}

void iodev_console_kick(void)
{
    iodev_console_write(NULL, 0);

    for (iodev_id_t id = 0; id < IODEV_NUM; id++) {
        if (!iodevs[id])
            continue;
        if (!(iodevs[id]->usage & USAGE_CONSOLE))
            continue;

        iodev_handle_events(id);
    }
}

void iodev_console_flush(void)
{
    for (iodev_id_t id = 0; id < IODEV_NUM; id++) {
        if (!iodevs[id])
            continue;
        if (!(iodevs[id]->usage & USAGE_CONSOLE))
            continue;

        iodev_flush(id);
    }
}

void iodev_set_usage(iodev_id_t id, iodev_usage_t usage)
{
    if (iodevs[id])
        iodevs[id]->usage = usage;
}

iodev_usage_t iodev_get_usage(iodev_id_t id)
{
    if (iodevs[id])
        return iodevs[id]->usage;
    return 0;
}

void *iodev_get_opaque(iodev_id_t id)
{
    if (id >= IODEV_MAX || !iodevs[id])
        return NULL;

    return iodevs[id]->opaque;
}

#ifndef STAGE1
size_t iodev_console_snapshot(char *dst, size_t max_len)
{
    if (!dst || max_len == 0)
        return 0;

    bool do_lock = mmu_active();
    if (do_lock)
        spin_lock(&console_lock);

    size_t avail = con_wp > CONSOLE_BUFFER_SIZE ? CONSOLE_BUFFER_SIZE : con_wp;
    size_t copy = avail < max_len ? avail : max_len;
    size_t start = con_wp - copy;
    size_t done = 0;

    while (done < copy) {
        size_t pos = (start + done) % CONSOLE_BUFFER_SIZE;
        size_t chunk = min(copy - done, CONSOLE_BUFFER_SIZE - pos);
        memcpy(dst + done, &con_buf[pos], chunk);
        done += chunk;
    }

    if (do_lock)
        spin_unlock(&console_lock);

    return copy;
}
#endif
