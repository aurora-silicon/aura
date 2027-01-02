/* SPDX-License-Identifier: MIT */
/*
 * On-screen log strip (see hv_logstrip.h).
 *
 * Ways this can go wrong, and what the code does about each:
 *  - the guest's serial driver spins on UTRSTAT.TXBE / UFSTAT.TXFULL: reads always
 *    report an empty, not-full transmitter, so no guest write ever waits;
 *  - the guest polls the receiver: RXD and the RX count stay 0, URXH reads 0;
 *  - the trapped page covers another device: the page comes from uart0's own ADT
 *    reg and is refused unless it is exactly one 16K page;
 *  - console output recursing into this file: nothing here prints;
 *  - several CPUs writing at once: one short spinlock, no allocation;
 *  - covering the Windows desktop for good: drawn only for HV_LOGSTRIP_SECONDS.
 */
#include "hv_logstrip.h"
#include "hv.h"

#include "../../utils.h"
#include "string.h"

static DECLARE_SPINLOCK(ls_lock);

struct ls_ring {
    char line[HV_LOGSTRIP_MAX_LINES][HV_LOGSTRIP_COLS + 1];
    u32 lines; /* capacity in use: HOST_LINES or GUEST_LINES */
    u32 head;  /* next slot */
    u32 count;
    char cur[HV_LOGSTRIP_COLS + 1];
    u32 cur_len;
};

static struct ls_ring ls_guest = {.lines = HV_LOGSTRIP_GUEST_LINES};
static struct ls_ring ls_host = {.lines = HV_LOGSTRIP_HOST_LINES};
static u64 ls_guest_bytes;
static u64 ls_start_counter;
static bool ls_started;
static bool ls_forced;
static bool ls_clean_exit;
static enum hv_logstrip_mode ls_mode = HV_LOGSTRIP_DEFAULT;

static void ls_commit(struct ls_ring *r)
{
    if (!r->cur_len)
        return;
    r->cur[r->cur_len] = 0;
    memcpy(r->line[r->head], r->cur, r->cur_len + 1);
    r->head = (r->head + 1) % r->lines;
    if (r->count < r->lines)
        r->count++;
    r->cur_len = 0;
}

static void ls_putc_locked(struct ls_ring *r, u8 c)
{
    if (c == '\n') {
        ls_commit(r);
        return;
    }
    if (c == '\r' || c == 0)
        return;
    if (c == '\t')
        c = ' ';
    if (c < 0x20 || c > 0x7e)
        c = '.';
    if (r->cur_len == HV_LOGSTRIP_COLS)
        ls_commit(r);
    r->cur[r->cur_len++] = (char)c;
}

void hv_logstrip_host_write(const void *buf, size_t length)
{
    if (!buf || !length)
        return;
    const u8 *p = buf;
    spin_lock(&ls_lock);
    for (size_t i = 0; i < length; i++)
        ls_putc_locked(&ls_host, p[i]);
    spin_unlock(&ls_lock);
}

void hv_logstrip_guest_putc(u8 c)
{
    spin_lock(&ls_lock);
    ls_guest_bytes++;
    ls_putc_locked(&ls_guest, c);
    spin_unlock(&ls_lock);
}

void hv_logstrip_set_mode(enum hv_logstrip_mode mode)
{
    if (mode != HV_LOGSTRIP_OFF && mode != HV_LOGSTRIP_ON)
        mode = HV_LOGSTRIP_DEFAULT;
    __atomic_store_n(&ls_mode, mode, __ATOMIC_RELEASE);
}

bool hv_logstrip_normal_hidden(bool soc_hide)
{
    enum hv_logstrip_mode mode = __atomic_load_n(&ls_mode, __ATOMIC_ACQUIRE);
    if (mode == HV_LOGSTRIP_OFF)
        return true;
    if (mode == HV_LOGSTRIP_ON)
        return false;
    return soc_hide || HV_LOGSTRIP_SECONDS == 0;
}

static u32 ls_window_seconds(void)
{
    enum hv_logstrip_mode mode = __atomic_load_n(&ls_mode, __ATOMIC_ACQUIRE);
    if (mode == HV_LOGSTRIP_OFF)
        return 0;
    if (HV_LOGSTRIP_SECONDS > 0)
        return HV_LOGSTRIP_SECONDS;
    return mode == HV_LOGSTRIP_ON ? HV_LOGSTRIP_DEFAULT_SECONDS : 0;
}

void hv_logstrip_start(void)
{
    ls_start_counter = hv_host_counter();
    __atomic_store_n(&ls_started, true, __ATOMIC_RELEASE);
}

static u64 ls_seconds(void)
{
    if (!__atomic_load_n(&ls_started, __ATOMIC_ACQUIRE))
        return 0;
    u64 freq = mrs(CNTFRQ_EL0);
    return freq ? (hv_host_counter() - ls_start_counter) / freq : 0;
}

void hv_logstrip_force(void)
{
    __atomic_store_n(&ls_forced, true, __ATOMIC_RELEASE);
}

void hv_logstrip_clean_exit(void)
{
    __atomic_store_n(&ls_clean_exit, true, __ATOMIC_RELEASE);
}

bool hv_logstrip_exit_was_clean(void)
{
    return __atomic_load_n(&ls_clean_exit, __ATOMIC_ACQUIRE);
}

bool hv_logstrip_visible(void)
{
    if (__atomic_load_n(&ls_forced, __ATOMIC_ACQUIRE))
        return true;
    u32 window = ls_window_seconds();
    if (!window || !__atomic_load_n(&ls_started, __ATOMIC_ACQUIRE))
        return false;
    /* Keep normal boots clean and fast; show the strip automatically only if
     * shadow FB stays active past HV_LOGSTRIP_DELAY_SECONDS (e.g. a silent
     * firmware/boot hang), unless the configured window itself is shorter. */
    u32 delay = window > HV_LOGSTRIP_DELAY_SECONDS ? HV_LOGSTRIP_DELAY_SECONDS : 0;
    u64 secs = ls_seconds();
    return secs >= delay && secs < window;
}

static u32 ls_copy_ring(const struct ls_ring *r, char rows[][HV_LOGSTRIP_COLS + 1], u32 n,
                        u32 max_rows, char tag)
{
    u32 first = (r->head + r->lines - r->count) % r->lines;
    for (u32 i = 0; i < r->count && n < max_rows; i++) {
        const char *s = r->line[(first + i) % r->lines];
        rows[n][0] = tag;
        rows[n][1] = ' ';
        size_t len = strlen(s);
        if (len > HV_LOGSTRIP_COLS - 2)
            len = HV_LOGSTRIP_COLS - 2;
        memcpy(&rows[n][2], s, len);
        rows[n][2 + len] = 0;
        n++;
    }
    /* The line still being written is the most telling one in a hang. */
    if (r->cur_len && n < max_rows) {
        rows[n][0] = tag;
        rows[n][1] = '>';
        u32 len = r->cur_len > HV_LOGSTRIP_COLS - 2 ? HV_LOGSTRIP_COLS - 2 : r->cur_len;
        memcpy(&rows[n][2], r->cur, len);
        rows[n][2 + len] = 0;
        n++;
    }
    return n;
}

static void ls_guest_emit(void *ctx, u8 c)
{
    ls_putc_locked((struct ls_ring *)ctx, c);
}

u32 hv_logstrip_snapshot(char rows[][HV_LOGSTRIP_COLS + 1], u32 max_rows)
{
    if (!max_rows)
        return 0;
    u32 n = 0;
    spin_lock(&ls_lock);
    u64 guest_bytes = ls_guest_bytes;
    if (hv_standalone_uart_tail(NULL, NULL)) {
        ls_guest.head = 0;
        ls_guest.count = 0;
        ls_guest.cur_len = 0;
        guest_bytes = hv_standalone_uart_tail(ls_guest_emit, &ls_guest);
    }
    u32 window = ls_window_seconds();
    if (window)
        snprintf(rows[n++], HV_LOGSTRIP_COLS + 1,
                 "AURA HV LOG  t+%lus (hidden after %us)  guest uart %lu bytes", ls_seconds(),
                 window, guest_bytes);
    else
        snprintf(rows[n++], HV_LOGSTRIP_COLS + 1,
                 "AURA HV LOG  t+%lus (fatal only)  guest uart %lu bytes", ls_seconds(),
                 guest_bytes);
    n = ls_copy_ring(&ls_host, rows, n, max_rows, 'H');
    n = ls_copy_ring(&ls_guest, rows, n, max_rows, 'G');
    spin_unlock(&ls_lock);
    return n;
}
