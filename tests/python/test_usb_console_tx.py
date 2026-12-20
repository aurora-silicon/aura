"""Exercise short console writes and the MMU-off CDC path without a USB host."""

from pathlib import Path
import subprocess


SRC = Path(__file__).resolve().parents[2] / "src"


def run_host(tmp_path, code):
    binary = tmp_path / "tx"
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-x", "c",
                    "-", "-o", str(binary)], input=code, text=True, check=True)
    subprocess.run([str(binary)], check=True, timeout=5)


def test_partial_drop_note(tmp_path):
    source = (SRC / "iodev.c").read_text()
    state = source[source.index("struct console_drop {"):source.index("#endif", source.index("struct console_drop {"))]
    report = source[source.index("static bool console_report_drops("):
                    source.index("#endif", source.index("static bool console_report_drops("))]
    run_host(tmp_path, r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>
enum { IODEV_NUM = 2 };
typedef int iodev_id_t;
static char output[IODEV_NUM][128];
static size_t used[IODEV_NUM];
static ssize_t limit;

static ssize_t iodev_write_nonblocking(int id, const char *buf, size_t len)
{
    if (limit <= 0)
        return limit;
    if (len > (size_t)limit)
        len = limit;
    assert(used[id] + len < sizeof(output[id]));
    memcpy(output[id] + used[id], buf, len);
    used[id] += len;
    return len;
}
""" + state + report + r"""
int main(void)
{
    con_dropped[0].pending = 9;
    assert(!console_report_drops(0));
    con_dropped[0].pending += 1; /* No prefix sent, coalesce the extra byte. */
    limit = 21;
    assert(!console_report_drops(0));
    con_dropped[0].pending += 3;
    limit = -1;
    assert(!console_report_drops(0));
    assert(used[0] == 21);
    con_dropped[1].pending = 5;
    limit = 64;
    assert(console_report_drops(1));
    assert(!strcmp(output[1], "\n[console: dropped 5 bytes]\n"));
    limit = 1;
    while (!console_report_drops(0)) {}
    assert(console_report_drops(0));
    assert(!strcmp(output[0], "\n[console: dropped 10 bytes]\n\n[console: dropped 3 bytes]\n"));
}
""")


def test_cdc_nonblocking_and_event_reentry(tmp_path):
    source = (SRC / "usb_dwc3_impl.inc").read_text()
    guards = source[source.index("static bool usb_dwc3_tx_lock("):
                    source.index("static void usb_dwc3_cdc_start_bulk_in_xfer_locked(")]
    write = source[source.index("static size_t usb_dwc3_write_tx_ring("):
                   source.index("void usb_dwc3_putbyte(")]
    events = source[source.index("static inline bool usb_dwc3_in_events("):
                    source.index("static void usb_dwc3_handle_events_once(dwc3_dev_t *dev)\n{")]
    queue = source[source.index("size_t usb_dwc3_queue_nonblocking("):
                   source.index("#endif", source.index("size_t usb_dwc3_queue_nonblocking("))]
    run_host(tmp_path, r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
typedef unsigned cdc_acm_pipe_id_t;
typedef struct { size_t room; } ringbuffer_t;
typedef struct {
    bool failed;
    int events_owner, bulk_in_lock;
    struct { bool ready; ringbuffer_t *device2host; unsigned ep_in; } pipe[2];
} dwc3_dev_t;
static int mmu, locked, starts, events, no_console;
static void iodev_console_enter_nolock(void) { assert(mmu); no_console++; }
static void iodev_console_leave_nolock(void) { assert(mmu && no_console); no_console--; }
static int smp_id(void) { return 1; }
static bool mmu_active(void) { return mmu; }
static void spin_lock(int *lock) { assert(mmu && !*lock); *lock = locked = 1; }
static void spin_unlock(int *lock) { assert(mmu && *lock); *lock = locked = 0; }
static size_t ringbuffer_write(const void *buf, size_t n, ringbuffer_t *ring)
{
    assert(locked == mmu && buf);
    if (n > ring->room)
        n = ring->room;
    ring->room -= n;
    return n;
}
static void usb_dwc3_cdc_start_bulk_in_xfer_locked(dwc3_dev_t *dev, unsigned ep)
{
    assert(no_console == mmu && dev->bulk_in_lock == mmu && ep == 5);
    starts++;
}
""" + guards + events + write + queue + r"""
static void usb_dwc3_handle_events_once(dwc3_dev_t *dev)
{
    assert(usb_dwc3_in_events(dev) && no_console == mmu && locked == mmu);
    events++;
    usb_dwc3_handle_events(dev); /* An EP0 debug print must not dispatch recursively. */
}
int main(void)
{
    for (mmu = 0; mmu < 2; mmu++) {
        ringbuffer_t tx = {2};
        dwc3_dev_t d = {.pipe = {[1] = {true, &tx, 5}}};
        starts = events = 0;
        assert(usb_dwc3_queue_nonblocking(&d, 1, "abc", 3) == 2);
        assert(!usb_dwc3_queue_nonblocking(&d, 1, "c", 1));
        assert(!locked && starts == 2 && events == 0);
        d.pipe[1].ready = false;
        assert(!usb_dwc3_queue_nonblocking(&d, 1, "c", 1) && starts == 2);
        usb_dwc3_handle_events(&d);
        assert(events == 1 && !d.events_owner && !no_console && !locked);
        d.events_owner = 1;
        usb_dwc3_handle_events(&d);
        assert(events == 1 && d.events_owner == 1);
    }
}
""")


def test_resume_drains_only_accepted_bytes(tmp_path):
    source = (SRC / "sptm_virt_s2r.c").read_text()
    start = source.index("static void s2r_usb_ring_drain(void)")
    drain = source[start:source.index("\n}", start) + 2]
    run_host(tmp_path, r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>
typedef unsigned long u64;
#define S2R_USB_RING_BYTES 8UL
#define IODEV_USB_VUART 1
#define min(a, b) ((a) < (b) ? (a) : (b))
static const char s2r_usb_ring[] = "EFGHABCD";
static u64 s2r_usb_ring_wp = 12, s2r_usb_ring_rp = 4;
static char output[9];
static size_t room, used;
static int iodev_can_write(int id) { return id == IODEV_USB_VUART; }
static ssize_t iodev_write_nonblocking(int id, const char *src, size_t n)
{
    assert(id == IODEV_USB_VUART);
    n = min(n, room);
    memcpy(output + used, src, n);
    used += n;
    return n;
}
""" + drain + r"""
int main(void)
{
    s2r_usb_ring_drain();
    assert(s2r_usb_ring_rp == 4);
    room = 2;
    s2r_usb_ring_drain();
    assert(s2r_usb_ring_rp == 6);
    room = 8;
    s2r_usb_ring_drain();
    s2r_usb_ring_drain();
    assert(s2r_usb_ring_rp == 12 && !strcmp(output, "ABCDEFGH"));
}
""")
