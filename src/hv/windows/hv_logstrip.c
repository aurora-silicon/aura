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

#include "../../adt.h"
#include "../../uart_regs.h"
#include "../../utils.h"
#include "string.h"

#define LS_PAGE 0x4000UL

static DECLARE_SPINLOCK(ls_lock);

struct ls_ring {
    char line[HV_LOGSTRIP_GUEST_LINES][HV_LOGSTRIP_COLS + 1];
    u32 lines; /* capacity in use: HOST_LINES or GUEST_LINES */
    u32 head;  /* next slot */
    u32 count;
    char cur[HV_LOGSTRIP_COLS + 1];
    u32 cur_len;
};

static struct ls_ring ls_guest = {.lines = HV_LOGSTRIP_GUEST_LINES};
static struct ls_ring ls_host = {.lines = HV_LOGSTRIP_HOST_LINES};
static u64 ls_uart_base;
static u64 ls_guest_bytes;
static u64 ls_start_counter;
static bool ls_started;
static bool ls_forced;
static bool ls_clean_exit;
static u32 ls_regs[LS_PAGE / 4];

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

static bool ls_uart_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(width);
    u64 off = (addr - ls_uart_base) & (LS_PAGE - 1);

    if (write) {
        if (off == UTXH) {
            hv_logstrip_guest_putc((u8)*val);
        } else if (off == UTRSTAT) {
            /* write-one-to-clear status: nothing latched here */
        } else {
            ls_regs[off / 4] = (u32)*val;
        }
        return true;
    }

    switch (off) {
        case UTRSTAT:
            *val = UTRSTAT_TXE | UTRSTAT_TXBE;
            break;
        case UFSTAT:
        case URXH:
            *val = 0;
            break;
        default:
            *val = ls_regs[off / 4];
            break;
    }
    return true;
}

int hv_logstrip_map_guest_uart(void)
{
    int path[8];
    u64 base = 0, size = 0;
    if (adt_path_offset_trace(adt, "/arm-io/uart0", path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &base, &size) < 0 || !base)
        return -1;
    u64 start = ALIGN_DOWN(base, LS_PAGE);
    if (ALIGN_UP(base + size, LS_PAGE) - start != LS_PAGE)
        return -1;
    ls_uart_base = start;
    return hv_map_hook(start, ls_uart_hook, LS_PAGE);
}

void hv_logstrip_start(void)
{
    ls_start_counter = hv_host_counter();
    __atomic_store_n(&ls_started, true, __ATOMIC_RELEASE);
}

static u64 ls_seconds(void)
{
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
    return __atomic_load_n(&ls_started, __ATOMIC_ACQUIRE) && ls_seconds() < HV_LOGSTRIP_SECONDS;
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

u32 hv_logstrip_snapshot(char rows[][HV_LOGSTRIP_COLS + 1], u32 max_rows)
{
    if (!max_rows)
        return 0;
    u32 n = 0;
    spin_lock(&ls_lock);
    snprintf(rows[n++], HV_LOGSTRIP_COLS + 1,
             "AURA HV LOG  t+%lus (hidden after %us)  guest uart %lu bytes", ls_seconds(),
             HV_LOGSTRIP_SECONDS, ls_guest_bytes);
    n = ls_copy_ring(&ls_host, rows, n, max_rows, 'H');
    n = ls_copy_ring(&ls_guest, rows, n, max_rows, 'G');
    spin_unlock(&ls_lock);
    return n;
}
